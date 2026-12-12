#!/usr/bin/env python3
"""Role 5: upload the mission and geofence to the simulator, then check them.

Usage:  python upload_and_check.py [connection]
"""
import os
import sys

os.environ["MAVLINK20"] = "1"  # fence upload needs MAVLink 2
from pymavlink import mavutil

CONNECTION = "tcp:127.0.0.1:5762"  # Mission Planner simulator
MISSION_FILE = "final_mission.waypoints"
FENCE_FILE = "mission_fence.waypoints"

MISSION = mavutil.mavlink.MAV_MISSION_TYPE_MISSION
FENCE = mavutil.mavlink.MAV_MISSION_TYPE_FENCE
FENCE_VERTEX = 5001


def read_file(filename):
    """Read a QGC WPL 110 file into a list of items."""
    with open(filename, encoding="utf-8") as f:
        lines = [line.split() for line in f if line.strip()]
    if not lines or lines[0][:3] != ["QGC", "WPL", "110"]:
        sys.exit(f"{filename} is not a QGC WPL 110 file")

    items = []
    for c in lines[1:]:
        items.append({
            "frame": int(c[2]),
            "command": int(c[3]),
            "p": [float(v) for v in c[4:8]],
            "x": int(round(float(c[8]) * 1e7)),
            "y": int(round(float(c[9]) * 1e7)),
            "z": float(c[10]),
        })
    return items


def wait_for(drone, types, mission_type, timeout=5):
    """Wait for one of these messages about this mission type."""
    while True:
        msg = drone.recv_match(type=types, blocking=True, timeout=timeout)
        if msg is None:
            sys.exit(f"Timed out waiting for {types}")
        if msg.mission_type == mission_type:
            return msg


def upload(drone, items, mission_type):
    drone.mav.mission_count_send(
        drone.target_system, drone.target_component, len(items), mission_type)

    while True:
        msg = wait_for(drone, ["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"],
                       mission_type)
        if msg.get_type() == "MISSION_ACK":
            if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                name = mavutil.mavlink.enums["MAV_MISSION_RESULT"][msg.type].name
                sys.exit(f"Upload rejected: {name}")
            return

        item = items[msg.seq]
        drone.mav.mission_item_int_send(
            drone.target_system, drone.target_component, msg.seq,
            item["frame"], item["command"], 0, 1,
            *item["p"], item["x"], item["y"], item["z"], mission_type)


def download(drone, mission_type):
    drone.mav.mission_request_list_send(
        drone.target_system, drone.target_component, mission_type)
    count = wait_for(drone, ["MISSION_COUNT"], mission_type).count

    items = []
    for seq in range(count):
        drone.mav.mission_request_int_send(
            drone.target_system, drone.target_component, seq, mission_type)
        msg = wait_for(drone, ["MISSION_ITEM_INT"], mission_type)
        while msg.seq != seq:
            msg = wait_for(drone, ["MISSION_ITEM_INT"], mission_type)
        items.append(msg)

    drone.mav.mission_ack_send(
        drone.target_system, drone.target_component,
        mavutil.mavlink.MAV_MISSION_ACCEPTED, mission_type)
    return items


def check(sent, got, name, skip_first=False):
    """Compare what we sent with what the drone stored."""
    if len(sent) != len(got):
        print(f"[FAIL] {name}: sent {len(sent)} items, drone has {len(got)}")
        return False

    ok = True
    # The autopilot replaces item 0 of a mission with its own home position
    for i in range(1 if skip_first else 0, len(sent)):
        s, g = sent[i], got[i]
        same = (
            s["command"] == g.command
            and abs(s["x"] - g.x) <= 100   # about 1 m
            and abs(s["y"] - g.y) <= 100
            and abs(s["z"] - g.z) <= 0.1
        )
        if s["command"] == mavutil.mavlink.MAV_CMD_DO_SET_SERVO:
            same = same and s["p"][0] == g.param1 and s["p"][1] == g.param2
        if s["command"] == FENCE_VERTEX:
            same = same and s["p"][0] == g.param1
        if not same:
            print(f"[FAIL] {name} item {i} is different")
            ok = False

    if ok:
        print(f"[OK] {name}: {len(sent)} items match")
    return ok


def main():
    connection = sys.argv[1] if len(sys.argv) > 1 else CONNECTION
    mission = read_file(MISSION_FILE)
    # The fence file has an extra first line that is not a corner of the fence
    fence = [i for i in read_file(FENCE_FILE) if i["command"] == FENCE_VERTEX]

    print(f"Connecting to {connection} ...")
    drone = mavutil.mavlink_connection(connection)
    if drone.wait_heartbeat(timeout=10) is None:
        sys.exit("No heartbeat. Is the simulator running?")
    print("Connected")

    upload(drone, fence, FENCE)
    fence_ok = check(fence, download(drone, FENCE), "Fence")

    upload(drone, mission, MISSION)
    mission_ok = check(mission, download(drone, MISSION), "Mission", skip_first=True)

    if not (fence_ok and mission_ok):
        sys.exit(1)
    print("Upload successful")


if __name__ == "__main__":
    main()
