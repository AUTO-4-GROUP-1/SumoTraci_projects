import traci
import traci.constants as tc
import time
import pytz
import datetime
import pandas as pd


# ─────────────────────────────────────────────
#  HELPERS
# ─────────────────────────────────────────────

def getdatetime():
    """Return current Ghana time as a formatted string."""
    utc_now = pytz.utc.localize(datetime.datetime.utcnow())
    currentDT = utc_now.astimezone(pytz.timezone("Africa/Accra"))
    return currentDT.strftime("%Y-%m-%d %H:%M:%S")


def flatten_list(_2d_list):
    flat_list = []
    for element in _2d_list:
        if isinstance(element, list):
            flat_list.extend(element)
        else:
            flat_list.append(element)
    return flat_list


# ─────────────────────────────────────────────
#  TRAFFIC LIGHT PHASE PLAN
#  Realistic Kumasi intersection cycle:
#    Phase 0 – Main road green   (30 s)
#    Phase 1 – Main road yellow  ( 4 s)
#    Phase 2 – Side road green   (25 s)
#    Phase 3 – Side road yellow  ( 4 s)
#    Phase 4 – Pedestrian green  (20 s)
#    Phase 5 – Pedestrian yellow ( 4 s)
# ─────────────────────────────────────────────

TRAFFIC_SIGNALS   = [
    "rrrrrrGGGGgGGGrr",   # Phase 0
    "yyyyyyyyrrrrrrrr",   # Phase 1
    "rrrrrGGGGGGrrrrr",   # Phase 2
    "rrrrryyyyyyrrrrr",   # Phase 3
    "GrrrrrrrrrrGGGGg",   # Phase 4
    "yrrrrrrrrrryyyyy",   # Phase 5
]
TRAFFIC_DURATIONS = [30, 4, 25, 4, 20, 4]   # seconds per phase

# How many simulation steps to hold each phase before advancing
# (SUMO default step length = 1 s, so steps ≈ seconds)
PHASE_HOLD_STEPS  = TRAFFIC_DURATIONS        # [30, 4, 25, 4, 20, 4]

CONTROLLED_SPEED  = 15   # m/s  ≈ 54 km/h – applied to 'veh2' only


# ─────────────────────────────────────────────
#  START SIMULATION
# ─────────────────────────────────────────────

sumoCmd = ["sumo-gui", "-c", r"C:\Users\mrden\Sumo\sim.sumocfg"]
traci.start(sumoCmd)

# ── Discover TLS IDs dynamically (no more hardcoded cluster strings) ──
all_tls_ids = traci.trafficlight.getIDList()
print(f"[INFO] Traffic lights found in network: {all_tls_ids}")

# Initialise phase tracking per TLS
tls_phase_index    = {tls: 0 for tls in all_tls_ids}   # current phase index
tls_phase_counter  = {tls: 0 for tls in all_tls_ids}   # steps spent in current phase

# Apply initial phase to every TLS
for tls in all_tls_ids:
    traci.trafficlight.setRedYellowGreenState(tls, TRAFFIC_SIGNALS[0])
    traci.trafficlight.setPhaseDuration(tls, TRAFFIC_DURATIONS[0])

# ─────────────────────────────────────────────
#  DATA CONTAINERS
# ─────────────────────────────────────────────

packBigData = []

COLUMN_NAMES = [
    'dateandtime', 'vehid', 'coord', 'gpscoord', 'spd',
    'edge', 'lane', 'displacement', 'turnAngle', 'nextTLS',
    'tflight', 'tl_state', 'tl_phase_duration',
    'tl_lanes_controlled', 'tl_program', 'tl_next_switch'
]
EMPTY_TLS_ROW = ['N/A', 'N/A', 'N/A', 'N/A', 'N/A', 'N/A']   # placeholder when no TLS match


# ─────────────────────────────────────────────
#  MAIN SIMULATION LOOP
# ─────────────────────────────────────────────

while traci.simulation.getMinExpectedNumber() > 0:

    traci.simulationStep()
    step_time = getdatetime()   # one timestamp per step (not per vehicle)

    vehicles      = traci.vehicle.getIDList()
    trafficlights = traci.trafficlight.getIDList()

    # ── Advance TLS phase plan ────────────────────────────────────────────
    for tls in trafficlights:
        tls_phase_counter[tls] += 1
        current_phase = tls_phase_index[tls]

        if tls_phase_counter[tls] >= PHASE_HOLD_STEPS[current_phase]:
            # Move to next phase (wrap around)
            tls_phase_counter[tls] = 0
            tls_phase_index[tls]   = (current_phase + 1) % len(TRAFFIC_SIGNALS)
            new_phase               = tls_phase_index[tls]

            try:
                traci.trafficlight.setRedYellowGreenState(tls, TRAFFIC_SIGNALS[new_phase])
                traci.trafficlight.setPhaseDuration(tls, TRAFFIC_DURATIONS[new_phase])
            except traci.exceptions.TraCIException as e:
                print(f"[WARN] Could not set TLS state for {tls}: {e}")

    # ── Vehicle loop ──────────────────────────────────────────────────────
    for vehid in vehicles:
        try:
            x, y         = traci.vehicle.getPosition(vehid)
            coord        = [x, y]
            lon, lat     = traci.simulation.convertGeo(x, y)
            gpscoord     = [lon, lat]
            spd          = round(traci.vehicle.getSpeed(vehid) * 3.6, 2)
            edge         = traci.vehicle.getRoadID(vehid)
            lane         = traci.vehicle.getLaneID(vehid)
            displacement = round(traci.vehicle.getDistance(vehid), 2)
            turnAngle    = round(traci.vehicle.getAngle(vehid), 2)
            nextTLS      = traci.vehicle.getNextTLS(vehid)

        except traci.exceptions.TraCIException as e:
            print(f"[WARN] Skipping vehicle {vehid}: {e}")
            continue

        vehList = [step_time, vehid, coord, gpscoord, spd,
                   edge, lane, displacement, turnAngle, nextTLS]

        print(
            f"Vehicle: {vehid} | Time: {step_time} | "
            f"GPS: ({lon:.5f}, {lat:.5f}) | Speed: {spd} km/h | "
            f"Edge: {edge} | Lane: {lane} | Dist: {displacement} m | "
            f"Angle: {turnAngle}° | Next TLS: {nextTLS}"
        )

        # ── Speed override for veh2 ───────────────────────────────────────
        if vehid == 'veh2':
            try:
                traci.vehicle.setSpeedMode('veh2', 0)
                traci.vehicle.setSpeed('veh2', CONTROLLED_SPEED)
            except traci.exceptions.TraCIException as e:
                print(f"[WARN] Could not set speed for veh2: {e}")

        # ── Match vehicle lane to a TLS ───────────────────────────────────
        tlsList = list(EMPTY_TLS_ROW)   # default: no TLS match

        for tls_id in trafficlights:
            try:
                controlled_lanes = traci.trafficlight.getControlledLanes(tls_id)
            except traci.exceptions.TraCIException:
                continue

            if lane in controlled_lanes:
                try:
                    tflight          = tls_id
                    tl_state         = traci.trafficlight.getRedYellowGreenState(tls_id)
                    tl_phase_dur     = traci.trafficlight.getPhaseDuration(tls_id)
                    tl_lanes         = traci.trafficlight.getControlledLanes(tls_id)
                    tl_program       = traci.trafficlight.getCompleteRedYellowGreenDefinition(tls_id)
                    tl_next_switch   = traci.trafficlight.getNextSwitch(tls_id)

                    tlsList = [tflight, tl_state, tl_phase_dur,
                               tl_lanes, tl_program, tl_next_switch]

                    print(
                        f"  TLS: {tls_id} | State: {tl_state} | "
                        f"Phase dur: {tl_phase_dur}s | Next switch: {tl_next_switch}"
                    )
                except traci.exceptions.TraCIException as e:
                    print(f"[WARN] TLS data error for {tls_id}: {e}")
                break   # stop at first matching TLS

        # ── Pack row (always 16 columns) ──────────────────────────────────
        packBigData.append(flatten_list([vehList, tlsList]))


# ─────────────────────────────────────────────
#  CLOSE & EXPORT
# ─────────────────────────────────────────────

traci.close()
print("[INFO] Simulation complete. Exporting data...")

dataset = pd.DataFrame(packBigData, columns=COLUMN_NAMES)
output_path = "output.xlsx"
dataset.to_excel(output_path, index=False)
print(f"[INFO] Data exported to {output_path}  ({len(dataset)} rows)")

time.sleep(5)   