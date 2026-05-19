import traci
import math
import pandas as pd
import pytz
import datetime

# Path to your SUMO config
sumocfg = r"C:\Users\mrden\Sumo\sim.sumocfg"
sumo_binary = r"C:\Program Files (x86)\Eclipse\Sumo\bin\sumo-gui.exe"

MAX_VEHICLES = 100  # Cap the number of vehicles in the simulation to prevent overload

# -----------------------------------------------
# Timestamp function - Ghana timezone
# -----------------------------------------------
def getdatetime():
    utc_now = pytz.utc.localize(datetime.datetime.utcnow())
    currentDT = utc_now.astimezone(pytz.timezone("Africa/Accra"))
    return currentDT.strftime("%Y-%m-%d %H:%M:%S")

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
# TTC - Time to Collision
# -----------------------------------------------
def calculate_ttc(speed_ego, speed_leader, gap):
    relative_speed = speed_ego - speed_leader
    if relative_speed <= 0 or gap <= 0:
        return None
    return round(gap / relative_speed, 2)

# -----------------------------------------------
# Main Simulation
# -----------------------------------------------
traci.start([sumo_binary, "-c", sumocfg])

position_location_log = []
speed_motion_log = []
safety_collision_log = []

step = 0

while step < 1000:
    traci.simulationStep()
    sim_time = traci.simulation.getTime()
    timestamp = getdatetime()
    vehicles = traci.vehicle.getIDList()

    # Cap at 100 vehicles
    if len(vehicles) > MAX_VEHICLES:
        for vehid in vehicles[MAX_VEHICLES:]:
            traci.vehicle.remove(vehid)
        vehicles = traci.vehicle.getIDList()

    for vehid in vehicles:

        # --- Position & Location ---
        x, y = traci.vehicle.getPosition(vehid)
        lon, lat = traci.simulation.convertGeo(x, y)
        edge = traci.vehicle.getRoadID(vehid)
        lane = traci.vehicle.getLaneID(vehid)
        lane_position = round(traci.vehicle.getLanePosition(vehid), 2)
        distance = round(traci.vehicle.getDistance(vehid), 2)

        position_location_log.append({
            "timestamp": timestamp,
            "sim_time_s": sim_time,
            "veh_id": vehid,
            "x": round(x, 4),
            "y": round(y, 4),
            "longitude": round(lon, 6),
            "latitude": round(lat, 6),
            "edge_id": edge,
            "lane_id": lane,
            "lane_position_m": lane_position,
            "total_distance_m": distance,
        })

        # --- Speed & Motion ---
        speed_ms = traci.vehicle.getSpeed(vehid)
        speed_kmh = round(speed_ms * 3.6, 2)
        acceleration = round(traci.vehicle.getAcceleration(vehid), 4)
        heading = round(traci.vehicle.getAngle(vehid), 2)
        slope = round(traci.vehicle.getSlope(vehid), 4)

        speed_motion_log.append({
            "timestamp": timestamp,
            "sim_time_s": sim_time,
            "veh_id": vehid,
            "speed_ms": round(speed_ms, 4),
            "speed_kmh": speed_kmh,
            "acceleration_ms2": acceleration,
            "heading_deg": heading,
            "slope_deg": slope,
        })

        # --- Safety & Collision ---
        leader = traci.vehicle.getLeader(vehid, 100)
        follower = traci.vehicle.getFollower(vehid, 100)
        next_tls = traci.vehicle.getNextTLS(vehid)

        leader_id = leader[0] if leader else None
        gap_to_leader = round(leader[1], 2) if leader else None
        follower_id = follower[0] if follower else None
        gap_to_follower = round(follower[1], 2) if follower else None

        # TTC calculation
        if leader:
            leader_speed = traci.vehicle.getSpeed(leader_id)
            ttc = calculate_ttc(speed_ms, leader_speed, gap_to_leader)
        else:
            ttc = None

        # Collision risk level
        if ttc is None:
            risk = "NO RISK"
        elif ttc < 1.5:
            risk = "CRITICAL"
        elif ttc < 3.0:
            risk = "WARNING"
        else:
            risk = "LOW RISK"

        # Next traffic light info
        tls_id = next_tls[0][0] if next_tls else None
        tls_dist = round(next_tls[0][2], 2) if next_tls else None
        tls_state = next_tls[0][3] if next_tls else None

        safety_collision_log.append({
            "timestamp": timestamp,
            "sim_time_s": sim_time,
            "veh_id": vehid,
            "leader_id": leader_id,
            "gap_to_leader_m": gap_to_leader,
            "follower_id": follower_id,
            "gap_to_follower_m": gap_to_follower,
            "ttc_s": ttc,
            "collision_risk": risk,
            "next_tls_id": tls_id,
            "next_tls_distance_m": tls_dist,
            "next_tls_state": tls_state,
        })

    # Print summary every 100 steps
    if step % 100 == 0:
        critical = [r for r in safety_collision_log if r["collision_risk"] == "CRITICAL"]
        print(f"Step {step} | Time: {sim_time}s | Vehicles: {len(vehicles)} | Critical Alerts: {len(critical)}")

    step += 1

print("Simulation complete.")
traci.close()

# -----------------------------------------------
# Export to Excel - 3 separate sheets
# -----------------------------------------------
output_path = r"C:\Users\mrden\Sumo\vehicle_data.xlsx"

with pd.ExcelWriter(output_path) as writer:
    pd.DataFrame(position_location_log).to_excel(writer, sheet_name="Position_Location", index=False)
    pd.DataFrame(speed_motion_log).to_excel(writer, sheet_name="Speed_Motion", index=False)
    pd.DataFrame(safety_collision_log).to_excel(writer, sheet_name="Safety_Collision", index=False)

print(f"Data exported to {output_path}")