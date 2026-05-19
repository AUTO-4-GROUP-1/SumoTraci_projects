import traci
import math
import pandas as pd

# Path to your SUMO config
sumocfg = r"C:\Users\mrden\Sumo\sim.sumocfg"
sumo_binary = r"C:\Program Files (x86)\Eclipse\Sumo\bin\sumo-gui.exe"

# -----------------------------------------------
# Haversine formula - distance between two GPS points
# -----------------------------------------------
def haversine(lon1, lat1, lon2, lat2):
    R = 6371000  # Earth radius in meters
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = math.sin(dphi/2)**2 + math.cos(phi1)*math.cos(phi2)*math.sin(dlambda/2)**2
    return 2 * R * math.asin(math.sqrt(a))

# -----------------------------------------------
# TTC - Time to Collision calculation
# -----------------------------------------------
def calculate_ttc(speed_ego, speed_leader, gap):
    relative_speed = speed_ego - speed_leader
    if relative_speed <= 0 or gap <= 0:
        return None  # No collision risk
    return round(gap / relative_speed, 2)

# -----------------------------------------------
# Build BSM for a single vehicle
# -----------------------------------------------
def get_bsm(vehid, sim_time):
    x, y = traci.vehicle.getPosition(vehid)
    lon, lat = traci.simulation.convertGeo(x, y)
    speed = round(traci.vehicle.getSpeed(vehid) * 3.6, 2)       # km/h
    acceleration = round(traci.vehicle.getAcceleration(vehid), 4)
    heading = round(traci.vehicle.getAngle(vehid), 2)
    edge = traci.vehicle.getRoadID(vehid)
    lane = traci.vehicle.getLaneID(vehid)
    distance = round(traci.vehicle.getDistance(vehid), 2)
    next_tls = traci.vehicle.getNextTLS(vehid)

    # Leader vehicle info
    leader = traci.vehicle.getLeader(vehid, 100)  # Look 100m ahead
    leader_id = leader[0] if leader else None
    gap = round(leader[1], 2) if leader else None

    # TTC calculation
    if leader:
        leader_speed = traci.vehicle.getSpeed(leader_id)
        ego_speed = traci.vehicle.getSpeed(vehid)
        ttc = calculate_ttc(ego_speed, leader_speed, gap)
    else:
        ttc = None

    return {
        "sim_time": sim_time,
        "veh_id": vehid,
        "lat": lat,
        "lon": lon,
        "speed_kmh": speed,
        "acceleration": acceleration,
        "heading": heading,
        "edge": edge,
        "lane": lane,
        "distance_m": distance,
        "next_tls": next_tls,
        "leader_id": leader_id,
        "gap_to_leader_m": gap,
        "ttc_s": ttc,
    }

# -----------------------------------------------
# V2V Communication - share BSM between vehicles
# -----------------------------------------------
def simulate_v2v(bsm_map, comm_range=200):
    alerts = []
    veh_ids = list(bsm_map.keys())

    for i in range(len(veh_ids)):
        for j in range(i + 1, len(veh_ids)):
            v1 = bsm_map[veh_ids[i]]
            v2 = bsm_map[veh_ids[j]]

            # Calculate distance between two vehicles
            dist = haversine(v1["lon"], v1["lat"], v2["lon"], v2["lat"])

            if dist <= comm_range:  # Within V2V communication range
                alert = {
                    "sim_time": v1["sim_time"],
                    "veh_A": v1["veh_id"],
                    "veh_B": v2["veh_id"],
                    "distance_m": round(dist, 2),
                    "veh_A_speed": v1["speed_kmh"],
                    "veh_B_speed": v2["speed_kmh"],
                    "veh_A_ttc": v1["ttc_s"],
                    "veh_B_ttc": v2["ttc_s"],
                    "alert": "WARNING" if (v1["ttc_s"] and v1["ttc_s"] < 3) or
                                         (v2["ttc_s"] and v2["ttc_s"] < 3) else "SAFE"
                }
                alerts.append(alert)

    return alerts

# -----------------------------------------------
# Main Simulation
# -----------------------------------------------
traci.start([sumo_binary, "-c", sumocfg])

bsm_log = []
v2v_log = []
step = 0

while step < 1000:
    traci.simulationStep()
    sim_time = traci.simulation.getTime()
    vehicles = traci.vehicle.getIDList()

    # Build BSM for each vehicle
    bsm_map = {}
    for vehid in vehicles:
        bsm = get_bsm(vehid, sim_time)
        bsm_map[vehid] = bsm
        bsm_log.append(bsm)

    # Simulate V2V communication between vehicles
    alerts = simulate_v2v(bsm_map, comm_range=200)
    v2v_log.extend(alerts)

    # Print summary every 100 steps
    if step % 100 == 0:
        warnings = [a for a in alerts if a["alert"] == "WARNING"]
        print(f"Step {step} | Time: {sim_time}s | Vehicles: {len(vehicles)} | "
              f"V2V Pairs: {len(alerts)} | Warnings: {len(warnings)}")

    step += 1

print("Simulation complete.")
traci.close()

# -----------------------------------------------
# Export to Excel
# -----------------------------------------------
with pd.ExcelWriter(r"C:\Users\mrden\Sumo\v2v_output.xlsx") as writer:
    pd.DataFrame(bsm_log).to_excel(writer, sheet_name="BSM_Data", index=False)
    pd.DataFrame(v2v_log).to_excel(writer, sheet_name="V2V_Alerts", index=False)

print("Data exported to v2v_output.xlsx")