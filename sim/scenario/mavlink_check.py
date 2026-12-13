#!/usr/bin/env python3
"""Phase 1 check: MAVLink loop of one simulated Pi, and ArduCopter 4.5.3 GUIDED timeouts.

    bash sim/run.sh check [--uav 1]

1. /uavN/mpc/link_status (/mpc/link_status with one UAV) reports connected (SITL serial0 -> mavlink-router -> bridge -> solo_link).
2. Virtual pilot (serial1): GUIDED, arm, takeoff to 3 m.
3. FC timeout: 1 m/s east sent straight to the FC (SET_POSITION_TARGET_LOCAL_NED, as the bridge
   sends it), then nothing at all -> how long 4.5.3 keeps the last velocity (audit 3.2: "3 s,
   not verified on this Solo"). Done before any cmd_vel, while the bridge still sends nothing.
4. /soloN/cmd_vel 1 m/s east through the bridge moves the vehicle; stop publishing -> the bridge
   sends V=0 after cmd_timeout_s (0.5 s): time until the vehicle is below 0.2 m/s.
5. LAND. Prints one JSON summary line and RESULT: OK/FAILED.
"""
import argparse
import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from pymavlink import mavutil
from std_msgs.msg import String

from pilot import Pilot

mav = mavutil.mavlink


def speed(state):
    return math.hypot(state.get("vx", 0.0), state.get("vy", 0.0))


def hold_time(pilot, last_cmd, threshold=0.5, limit=10.0):
    """Seconds after the last command until the horizontal speed falls below threshold."""
    while time.monotonic() - last_cmd < limit:
        if speed(pilot.state) < threshold:
            return time.monotonic() - last_cmd
        time.sleep(0.02)
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--gz-ip", required=True)
    parser.add_argument("--uav", type=int, default=1)
    args, _ = parser.parse_known_args()
    i = args.uav - 1
    solo, uav = f"solo{args.uav}", f"uav{args.uav}"
    result = {"uav": uav}

    rclpy.init()
    node = rclpy.create_node("sim_mavlink_check")
    link = {}
    for topic in (f"/{uav}/mpc/link_status", "/mpc/link_status"):   # fleet / single-UAV launch
        node.create_subscription(String, topic, lambda m: link.update(json.loads(m.data)), 10)
    cmd = node.create_publisher(Twist, f"/{solo}/cmd_vel", 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    ok = True
    pilot = Pilot(args.gz_ip, i)
    try:
        end = time.monotonic() + 30
        while time.monotonic() < end and not link.get("connected"):
            time.sleep(0.2)
        result["link_connected"] = bool(link.get("connected"))
        result["origin_ready"] = bool(link.get("origin_ready"))
        ok &= result["link_connected"]

        pilot.takeoff(3.0, hold=None)
        result["takeoff_alt"] = round(pilot.state["alt"], 2)

        # 3. FC timeout, commands straight to the FC.
        for _ in range(40):
            with pilot.lock:
                pilot.link.mav.set_position_target_local_ned_send(
                    0, *pilot.target, mav.MAV_FRAME_LOCAL_NED, 0x0DC7, 0, 0, 0, 0.0, 1.0, 0.0,
                    0, 0, 0, 0, 0)
            time.sleep(0.1)
        last = time.monotonic()
        result["fc_speed_before_stop"] = round(speed(pilot.state), 2)
        held = hold_time(pilot, last)
        result["fc_guided_velocity_timeout_s"] = None if held is None else round(held, 2)
        ok &= held is not None
        pilot.wait(lambda s: speed(s) < 0.1, 5.0)

        # 4. cmd_vel through the bridge.
        twist = Twist()
        twist.linear.x = 1.0                       # ENU east
        for _ in range(40):
            cmd.publish(twist)
            time.sleep(0.1)
        result["bridge_speed"] = round(pilot.state.get("vy", 0.0), 2)   # NED vy = east
        ok &= result["bridge_speed"] > 0.7
        last = time.monotonic()
        stopped = hold_time(pilot, last, threshold=0.2)
        result["bridge_stop_s"] = None if stopped is None else round(stopped, 2)
        ok &= stopped is not None and stopped < 3.0
    except Exception as exc:
        result["error"] = str(exc)
        ok = False
    finally:
        try:
            pilot.land()
        except Exception as exc:
            result["land_error"] = str(exc)
        pilot.close()
        node.destroy_node()
        rclpy.try_shutdown()
    print(json.dumps(result))
    print("RESULT:", "OK" if ok else "FAILED")


if __name__ == "__main__":
    main()
