#!/usr/bin/env python3
"""Snapshot of the running simulation (bash sim/run.sh status): links, controllers, scans, RTF.

Waits (at most 10 s) until every link and controller has reported, then measures scan rates and
RTF over --seconds. Run on the gcs container; prints one line per UAV.
"""
import argparse
import json
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--uavs", type=int, default=3)
    parser.add_argument("--seconds", type=float, default=2.0)
    opts = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("sim_status")
    data = {}
    clock = []

    def keep(key):
        return lambda msg: data.__setitem__(key, (time.time(), msg))

    def count(key):
        def callback(msg):
            n, _ = data.get(key, (0, None))
            data[key] = (n + 1, msg)
        return callback

    single = opts.uavs == 1
    for i in range(opts.uavs):
        uav, solo = f"uav{i + 1}", f"solo{i + 1}"
        prefix = "/mpc" if single else f"/{uav}/mpc"
        node.create_subscription(String, f"{prefix}/link_status", keep(f"{uav}/link"), 10)
        node.create_subscription(String, f"{prefix}/status", keep(f"{uav}/mpc"), 10)
        node.create_subscription(LaserScan, f"/{solo}/scan", count(f"{solo}/scan"), qos_profile_sensor_data)
        node.create_subscription(PoseStamped, f"/sim/{solo}/ground_truth", keep(f"{solo}/gt"), 10)
    node.create_subscription(Clock, "/sim/clock",
                             lambda m: clock.append((time.time(), m.clock.sec + m.clock.nanosec * 1e-9)), 10)
    expected = [f"uav{i + 1}/{k}" for i in range(opts.uavs) for k in ("link", "mpc")]
    end = time.monotonic() + 10.0          # DDS discovery of the solo containers
    while time.monotonic() < end and not all(k in data for k in expected):
        rclpy.spin_once(node, timeout_sec=0.05)
    for key in [k for k in data if k.endswith("/scan")]:
        del data[key]
    clock.clear()
    end = time.monotonic() + opts.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

    rtf = None
    if len(clock) > 1 and clock[-1][0] > clock[0][0]:
        rtf = (clock[-1][1] - clock[0][1]) / (clock[-1][0] - clock[0][0])
    print(f"RTF: {rtf:.2f}" if rtf is not None else "RTF: no /sim/clock (physics sitl or Gazebo down)")
    for i in range(opts.uavs):
        uav, solo = f"uav{i + 1}", f"solo{i + 1}"
        link = json.loads(data[f"{uav}/link"][1].data) if f"{uav}/link" in data else {}
        mpc = json.loads(data[f"{uav}/mpc"][1].data) if f"{uav}/mpc" in data else {}
        scans = data.get(f"{solo}/scan", (0, None))[0] / opts.seconds
        gt = data.get(f"{solo}/gt")
        where = (f"gz=({gt[1].pose.position.x:.1f},{gt[1].pose.position.y:.1f},{gt[1].pose.position.z:.1f})"
                 if gt else "gz=-")
        print(f"{uav}/{solo}: link={'OK' if link.get('connected') else '-'} mode={link.get('mode')} "
              f"armed={link.get('armed')} alt={link.get('alt')} origin_ready={link.get('origin_ready')} "
              f"enabled={link.get('enabled')} problem={link.get('enable_problem')} | "
              f"controller={mpc.get('reason', '-')} | scan={scans:.1f} Hz | {where}")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
