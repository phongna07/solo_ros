#!/usr/bin/env python3
"""Republish the Gazebo LiDAR scans with wall-clock stamps: /sim/soloN/scan_raw -> /soloN/scan.

ros_gz_bridge stamps scans with simulation time, while the controller (use_sim_time false, as
on the Pi) compares them with the wall clock and rejects anything older than sensor_timeout_sim
as stale_scan. The LD19 driver stamps at reception on the Pi; this node does the same.
"""
import argparse

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanRestamp(Node):
    def __init__(self, names):
        super().__init__("scan_restamp")
        self.keep = []
        for name in names:
            pub = self.create_publisher(LaserScan, f"/{name}/scan", qos_profile_sensor_data)
            self.keep.append(self.create_subscription(
                LaserScan, f"/sim/{name}/scan_raw",
                lambda msg, p=pub, n=name: self.restamp(msg, p, n), qos_profile_sensor_data))
        self.get_logger().info(f"restamping /sim/<uav>/scan_raw -> /<uav>/scan for {names}")

    def restamp(self, msg, pub, name):
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f"{name}/lidar_link"
        pub.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--uavs", type=int, default=3)
    args, ros = parser.parse_known_args()
    rclpy.init(args=ros)
    node = ScanRestamp([f"solo{i + 1}" for i in range(args.uavs)])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
