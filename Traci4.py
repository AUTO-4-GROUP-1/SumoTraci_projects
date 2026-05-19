# Step 1: Add modules to provide access to specific libraries and functions
import os   # Module provides functions to handle file paths, directories, environment variables
import sys  # Module provides access to Python-specific system parameters and functions

# Step 2: Establish path to SUMO (SUMO_HOME)
if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.exit("Please declare environment variable 'SUMO_HOME'")

# Step 3: Add TraCI module
import traci

# Step 4: Launch SUMO and connect TraCI
sumo_binary = "sumo-gui"  # Change to "sumo" for headless (no GUI)
sumo_cmd = [sumo_binary, "-c", "C:/Users/mrden/Sumo/Test1.sumocfg"]
traci.start(sumo_cmd)

# Step 5: Define constants
PROXIMITY_THRESHOLD = 100  # Only adjust TLS if emergency vehicle is within 100 metres

# Step 6: Define Variables
# Dictionary that maps TLSID + direction to a desired phase index
desired_phase_mapping = {
    'Node2_EW': 0,  # EW represents Eastbound-Westbound
    'Node2_NS': 2,  # NS represents Northbound-Southbound
    'Node5_EW': 0,  # EW represents Eastbound-Westbound
    'Node5_NS': 2,  # NS represents Northbound-Southbound
    # Add any other traffic lights in the route of emergency vehicles as needed
}

adjusted_tls = {}  # Tracks adjusted traffic lights {tlsID: desired_phase}
step = 0


# Step 7: Define Functions

def get_emergency_vehicle_direction(vehicle_id):
    """
    Determines if the emergency vehicle is on a north-south or east-west edge
    based on the naming convention of the edges.
    """
    current_edge = traci.vehicle.getRoadID(vehicle_id).lower()
    print(f"  [INFO] Vehicle '{vehicle_id}' is on edge '{current_edge}'")
    if 'nb' in current_edge or 'sb' in current_edge:
        return 'NS'
    elif 'eb' in current_edge or 'wb' in current_edge:
        return 'EW'
    else:
        print(f"  [WARN] Could not determine direction for edge '{current_edge}'")
        return None


def process_emergency_vehicles(desired_phase_mapping, adjusted_tls, step):
    """
    Identifies emergency vehicles, adjusts traffic lights for them if needed,
    and resets traffic lights when no emergency vehicle is approaching.

    :param desired_phase_mapping: dict mapping "TLSID_direction" -> desired phase index
    :param adjusted_tls: dict tracking adjusted traffic lights {tlsID: desired_phase}
    :param step: current simulation step counter
    :return: updated step counter
    """
    # Identify all emergency vehicles currently in the simulation
    emergency_vehicles = [
        veh for veh in traci.vehicle.getIDList()
        if traci.vehicle.getTypeID(veh) == "emergency"
    ]

    # Track which TLS are actively being handled this step
    active_tls = set()

    for veh in emergency_vehicles:
        direction = get_emergency_vehicle_direction(veh)
        if not direction:
            continue

        next_tls = traci.vehicle.getNextTLS(veh)
        print(f"  [INFO] Next TLS for '{veh}': {next_tls}")

        if not next_tls:
            continue

        tls_info = next_tls[0]
        tlsID, linkIndex, distance, state = tls_info

        # Only act if the emergency vehicle is within the proximity threshold
        if distance > PROXIMITY_THRESHOLD:
            print(f"  [SKIP] TLS '{tlsID}' is {distance:.1f}m away — beyond threshold.")
            continue

        # Construct traffic light key (e.g. "Node2_EW")
        tl_key = f"{tlsID}_{direction}"
        desired_phase = desired_phase_mapping.get(tl_key)

        if desired_phase is None:
            print(f"  [WARN] No desired phase mapped for key '{tl_key}'")
            continue

        current_phase = traci.trafficlight.getPhase(tlsID)
        print(f"  [TLS] '{tlsID}' | Current phase: {current_phase} | "
              f"Desired phase: {desired_phase} | Distance: {distance:.1f}m")

        # Mark this traffic light as actively handled
        active_tls.add(tlsID)

        # Only adjust if not already set to the desired phase
        if adjusted_tls.get(tlsID) != desired_phase:
            adjusted_tls[tlsID] = desired_phase

            if current_phase == desired_phase:
                # Already in correct phase — extend green to hold it longer
                current_duration = traci.trafficlight.getPhaseDuration(tlsID)
                new_duration = max(20, current_duration + 10)
                traci.trafficlight.setPhaseDuration(tlsID, new_duration)
                print(f"  [ACT] Extended phase {current_phase} of '{tlsID}' "
                      f"to {new_duration}s")
            else:
                # Wrong phase — shorten current phase to cycle to desired phase faster
                # Minimum 1 second so SUMO registers the change reliably
                traci.trafficlight.setPhaseDuration(tlsID, 1)
                print(f"  [ACT] Shortened phase {current_phase} of '{tlsID}' to 1s "
                      f"to fast-cycle to phase {desired_phase}")

    # Reset traffic lights no longer needed by any emergency vehicle
    for tlsID in list(adjusted_tls.keys()):
        if tlsID not in active_tls:
            del adjusted_tls[tlsID]
            print(f"  [RESET] TLS '{tlsID}' returned to normal operation.")

    return step + 1


# Step 8: Run simulation until no more vehicles are expected
print("[START] Starting simulation...")
try:
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()  # Advance simulation by 1 step
        step = process_emergency_vehicles(desired_phase_mapping, adjusted_tls, step)
        print(f"[STEP {step}] Simulation step complete.")
except Exception as e:
    print(f"[ERROR] Simulation encountered an error at step {step}: {e}")
finally:
    # Step 9: Close TraCI connection cleanly whether or not an error occurred
    traci.close()
    print("[END] TraCI connection closed.")