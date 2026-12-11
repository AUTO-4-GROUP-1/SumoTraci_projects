#"""
#V2V Communication Simulation (Realistic Version)
#--------------------------------------------------
#Builds on the original TraCI-based BSM / V2V script by adding:

#  1. Probabilistic packet reception (distance-based sigmoid dropoff)
#      instead of a hard communication-range cutoff.
#   2. Topological line-of-sight approximation using the road network
#      graph, as a proxy for buildings/obstructions blocking signal.
#   3. Optional message latency (delayed delivery of alerts).
#   4. Dynamic TTC warning thresholds that scale with vehicle speed.
#   5. Optional channel-congestion penalty as vehicle density rises.

# Notes / documented limitations (be upfront about these in your report):
#   - Packet loss model is a simplified sigmoid, not a full radio
#     propagation model (no multipath, no antenna pattern, etc).
#   - LOS is approximated via road-network topology (hop distance
#     between edges), not true geometric ray-tracing against building
#     polygons. Good enough to catch "different street, building in
#     between" cases; not a physically exact LOS check.
#   - Congestion penalty is a simple linear proxy, not a MAC-layer
#     (e.g. CSMA/CA) contention model.
#"""

import math
import random
import traci
import pandas as pd
import sumolib

# =================================================
# Configuration
# =================================================
SUMOCFG = r"C:\Users\mrden\Documents\L400\Final year project\Actual_Sim_file\knust_environment.sumocfg"
SUMO_BINARY = r"C:\Program Files (x86)\Eclipse\Sumo\bin\sumo-gui.exe"
NET_FILE = r"C:\Users\mrden\Documents\L400\Final year project\Actual_Sim_file\Tech_Environment.net.xml"
OUTPUT_XLSX = r"C:\Users\mrden\Sumo\v2v_output_revised.xlsx"

COMM_RANGE = 100          # meters, center of the reception-probability sigmoid
SIGMOID_STEEPNESS = 0.15  # controls how sharply reception drops off near COMM_RANGE
LOS_MAX_HOPS = 2          # how many junction-hops away still counts as "visible"
LATENCY_STEPS = 1         # simulation steps of delay before a message is "delivered"
CONGESTION_MAX_CAPACITY = 20  # neighbors in range before congestion fully saturates
TOTAL_STEPS = 700

# =================================================
# Load the network once for topological LOS checks
# =================================================
net = sumolib.net.readNet(NET_FILE)
_los_cache = {}  # (edge1, edge2) -> bool, memoized per run since topology is static


# -----------------------------------------------
# Haversine formula - distance between two GPS points
# -----------------------------------------------
def haversine(lon1, lat1, lon2, lat2):
    R = 6371000  # Earth radius in meters
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2
    return 2 * R * math.asin(math.sqrt(a))


# -----------------------------------------------
# TTC - Time to Collision calculation
# -----------------------------------------------
def calculate_ttc(speed_ego, speed_leader, gap):
    relative_speed = speed_ego - speed_leader
    if relative_speed <= 0 or gap <= 0:
        return None  # No collision risk
    return round(gap / relative_speed, 2)


def get_ttc_threshold(speed_kmh):
    """Higher speed -> need a bigger time buffer to react safely."""
    if speed_kmh < 30:
        return 2.0
    elif speed_kmh < 60:
        return 3.0
    else:
        return 4.0


# -----------------------------------------------
# Packet reception model (probabilistic, distance-based)
# -----------------------------------------------
def packet_reception_probability(dist, comm_range=COMM_RANGE, steepness=SIGMOID_STEEPNESS):
    """
    Smooth sigmoid dropoff centered at comm_range, instead of a hard cutoff.
    ~1.0 well inside range, ~0.5 at comm_range, ~0.0 well beyond it.
    """
    return 1 / (1 + math.exp(steepness * (dist - comm_range)))


def congestion_penalty(num_neighbors_in_range, max_capacity=CONGESTION_MAX_CAPACITY):
    """Simple linear proxy for channel contention as local density rises."""
    return max(0.0, 1 - (num_neighbors_in_range / max_capacity))


def is_message_received(dist, num_neighbors_in_range=0, comm_range=COMM_RANGE):
    p = packet_reception_probability(dist, comm_range)
    p *= congestion_penalty(num_neighbors_in_range)
    return random.random() < p, p


# -----------------------------------------------
# Topological line-of-sight approximation
# -----------------------------------------------
def edges_are_topologically_close(edge1, edge2, max_hops=LOS_MAX_HOPS):
    """
    Treats two vehicles as "in line of sight" if their current edges are
    within max_hops junction-hops of each other in the road graph.
    This is a proxy for "probably no building/obstruction in between" -
    NOT true geometric ray tracing.
    """
    if not edge1 or not edge2:
        return False
    if edge1 == edge2:
        return True

    key = (edge1, edge2) if edge1 < edge2 else (edge2, edge1)
    if key in _los_cache:
        return _los_cache[key]

    try:
        e1 = net.getEdge(edge1)
        e2 = net.getEdge(edge2)
    except KeyError:
        # Internal/junction edges etc. that aren't in the net lookup -
        # fall back to "assume visible" rather than crash the sim.
        _los_cache[key] = True
        return True

    target_nodes = {e2.getFromNode(), e2.getToNode()}
    frontier = {e1.getFromNode(), e1.getToNode()}
    visited = set(frontier)

    for _ in range(max_hops):
        if frontier & target_nodes:
            _los_cache[key] = True
            return True
        next_frontier = set()
        for node in frontier:
            for edge in node.getIncoming() + node.getOutgoing():
                for n in (edge.getFromNode(), edge.getToNode()):
                    if n not in visited:
                        next_frontier.add(n)
        visited |= next_frontier
        frontier = next_frontier

    result = bool(frontier & target_nodes)
    _los_cache[key] = result
    return result


# -----------------------------------------------
# Build BSM for a single vehicle
# -----------------------------------------------
def get_bsm(vehid, sim_time):
    x, y = traci.vehicle.getPosition(vehid)
    lon, lat = traci.simulation.convertGeo(x, y)
    speed = round(traci.vehicle.getSpeed(vehid) * 3.6, 2)  # km/h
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
# V2V Communication - probabilistic, LOS-aware, congestion-aware
# -----------------------------------------------
def simulate_v2v(bsm_map, comm_range=COMM_RANGE):
    alerts = []
    veh_ids = list(bsm_map.keys())

    # Pre-compute rough neighbor counts (within comm_range, ignoring LOS)
    # to feed the congestion penalty.
    raw_neighbor_count = {vid: 0 for vid in veh_ids}
    pair_distances = {}
    for i in range(len(veh_ids)):
        for j in range(i + 1, len(veh_ids)):
            v1 = bsm_map[veh_ids[i]]
            v2 = bsm_map[veh_ids[j]]
            dist = haversine(v1["lon"], v1["lat"], v2["lon"], v2["lat"])
            pair_distances[(veh_ids[i], veh_ids[j])] = dist
            if dist <= comm_range:
                raw_neighbor_count[veh_ids[i]] += 1
                raw_neighbor_count[veh_ids[j]] += 1

    for (id_a, id_b), dist in pair_distances.items():
        v1 = bsm_map[id_a]
        v2 = bsm_map[id_b]

        # Skip pairs way outside any plausible range early (cheap distance check)
        if dist > comm_range * 3:
            continue

        # Topological line-of-sight approximation
        if not edges_are_topologically_close(v1["edge"], v2["edge"]):
            continue

        neighbors = max(raw_neighbor_count[id_a], raw_neighbor_count[id_b])
        received, prob = is_message_received(dist, neighbors, comm_range)
        if not received:
            continue

        threshold_a = get_ttc_threshold(v1["speed_kmh"])
        threshold_b = get_ttc_threshold(v2["speed_kmh"])
        is_warning = (v1["ttc_s"] is not None and v1["ttc_s"] < threshold_a) or \
                     (v2["ttc_s"] is not None and v2["ttc_s"] < threshold_b)

        alert = {
            "sim_time": v1["sim_time"],
            "veh_A": id_a,
            "veh_B": id_b,
            "distance_m": round(dist, 2),
            "reception_prob": round(prob, 3),
            "veh_A_speed": v1["speed_kmh"],
            "veh_B_speed": v2["speed_kmh"],
            "veh_A_ttc": v1["ttc_s"],
            "veh_B_ttc": v2["ttc_s"],
            "ttc_threshold_A": threshold_a,
            "ttc_threshold_B": threshold_b,
            "alert": "WARNING" if is_warning else "SAFE",
        }
        alerts.append(alert)

    return alerts


# =================================================
# Main Simulation
# =================================================
def main():
    traci.start([SUMO_BINARY, "-c", SUMOCFG])

    bsm_log = []
    v2v_log = []
    pending_messages = []  # (delivery_step, alert) for latency simulation
    step = 0

    while step < TOTAL_STEPS:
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
        new_alerts = simulate_v2v(bsm_map, comm_range=COMM_RANGE)

        # Queue alerts for delayed delivery (latency model)
        delivery_step = step + LATENCY_STEPS
        for alert in new_alerts:
            pending_messages.append((delivery_step, alert))

        # Release any messages whose delivery step has arrived
        ready = [msg for (dstep, msg) in pending_messages if dstep <= step]
        v2v_log.extend(ready)
        pending_messages = [(d, m) for (d, m) in pending_messages if d > step]

        # Print summary every 100 steps
        if step % 100 == 0:
            warnings = [a for a in ready if a["alert"] == "WARNING"]
            print(f"Step {step} | Time: {sim_time}s | Vehicles: {len(vehicles)} | "
                  f"V2V Pairs: {len(ready)} | Warnings: {len(warnings)}")

        step += 1

    # Flush any remaining queued messages at the end of the run
    v2v_log.extend([m for (_, m) in pending_messages])

    print("Simulation complete.")
    traci.close()

# -----------------------------------------------
# Export to Excel
# -----------------------------------------------
    with pd.ExcelWriter(OUTPUT_XLSX) as writer:
        pd.DataFrame(bsm_log).to_excel(writer, sheet_name="BSM_Data", index=False)
        pd.DataFrame(v2v_log).to_excel(writer, sheet_name="V2V_Alerts", index=False)

    print(f"Data exported to {OUTPUT_XLSX}")


if __name__ == "__main__":
    main()
