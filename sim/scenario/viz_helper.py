#!/usr/bin/env python3
"""Visualization-only topics for recording a simulation run (sim/run.sh scenario --bag).

Nothing in the stack subscribes to these; they only make the bag self-contained in RViz/Foxglove:
  /sim/obstacles          MarkerArray (latched + 1 Hz): pillars, field bounds, goal disc
  /tf_static              soloN/base_link -> soloN/lidar_link (sim_settings lidar_mount)
  /sim/soloN/gt_pose      Gazebo ground truth re-stamped to wall time, frame "world"
  /sim/soloN/gt_path      trail of gt_pose (5 Hz)
The raw /sim/soloN/ground_truth is stamped in simulated time in frame "line_2obs", which
RViz drops on a wall-clock replay; it is still recorded for plots.

Geometry is copied from sim/gz/worlds/line_2obs.sdf and sim/config/sim_field.yaml.
"""
import argparse
import math

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

PILLARS = [(10.0, 0.0), (20.0, 1.5)]   # line_2obs.sdf: r 0.4 m, 6 m high
PILLAR_R, PILLAR_H = 0.4, 6.0
GOAL_R = 3.0                            # metrics.py arrival radius (goal disc in the sdf)
CONFIG = "/sim/config"


def marker(ns, mid, kind, stamp, rgba):
    m = Marker()
    m.header.frame_id = "world"
    m.header.stamp = stamp
    m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
    m.pose.orientation.w = 1.0
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    m.frame_locked = True
    return m


class VizHelper:
    def __init__(self, node, uavs, goal):
        self.node = node
        with open(f"{CONFIG}/sim_field.yaml") as f:
            field = yaml.safe_load(f)
        with open(f"{CONFIG}/sim_settings.yaml") as f:
            mount = yaml.safe_load(f)["lidar_mount"]
        self.xlim, self.ylim, self.goal = field["xlim"], field["ylim"], goal

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.obstacles = node.create_publisher(MarkerArray, "/sim/obstacles", latched)
        self.publish_obstacles()
        node.create_timer(1.0, self.publish_obstacles)

        self.tf = StaticTransformBroadcaster(node)
        transforms = []
        for i in range(uavs):
            t = TransformStamped()
            t.header.stamp = node.get_clock().now().to_msg()
            t.header.frame_id = f"solo{i + 1}/base_link"
            t.child_frame_id = f"solo{i + 1}/lidar_link"
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = mount["xyz"]
            t.transform.rotation.z = math.sin(mount["yaw"] / 2)
            t.transform.rotation.w = math.cos(mount["yaw"] / 2)
            transforms.append(t)
        self.tf.sendTransform(transforms)

        self.paths = {}
        for i in range(uavs):
            name = f"solo{i + 1}"
            pose_pub = node.create_publisher(PoseStamped, f"/sim/{name}/gt_pose", 10)
            path_pub = node.create_publisher(Path, f"/sim/{name}/gt_path", 10)
            path = Path()
            path.header.frame_id = "world"
            self.paths[name] = [path, path_pub, pose_pub, None]
            node.create_subscription(PoseStamped, f"/sim/{name}/ground_truth",
                                     lambda m, n=name: self.on_truth(n, m), qos_profile_sensor_data)
        node.create_timer(0.2, self.publish_paths)

    def publish_obstacles(self):
        stamp = self.node.get_clock().now().to_msg()
        arr = MarkerArray()
        for k, (x, y) in enumerate(PILLARS):
            m = marker("pillars", k, Marker.CYLINDER, stamp, (0.6, 0.6, 0.6, 0.9))
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, PILLAR_H / 2
            m.scale.x = m.scale.y = 2 * PILLAR_R
            m.scale.z = PILLAR_H
            arr.markers.append(m)
        g = marker("goal", 0, Marker.CYLINDER, stamp, (0.1, 0.8, 0.1, 0.35))
        g.pose.position.x, g.pose.position.y = self.goal
        g.scale.x = g.scale.y = 2 * GOAL_R
        g.scale.z = 0.02
        arr.markers.append(g)
        b = marker("bounds", 0, Marker.LINE_STRIP, stamp, (1.0, 0.5, 0.0, 0.8))
        b.scale.x = 0.08
        (x0, x1), (y0, y1) = self.xlim, self.ylim
        for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)):
            p = type(g.pose.position)()
            p.x, p.y = float(x), float(y)
            b.points.append(p)
        arr.markers.append(b)
        self.obstacles.publish(arr)

    def on_truth(self, name, msg):
        out = PoseStamped()
        out.header.frame_id = "world"
        out.header.stamp = self.node.get_clock().now().to_msg()
        out.pose = msg.pose
        entry = self.paths[name]
        entry[2].publish(out)
        entry[3] = out

    def publish_paths(self):
        for path, pub, _, last in self.paths.values():
            if last is None:
                continue
            path.poses.append(last)
            path.header.stamp = last.header.stamp
            pub.publish(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--uavs", type=int, default=3)
    parser.add_argument("--goal", type=lambda s: [float(v) for v in s.split(",")], default=[30.0, 0.0])
    opts = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("sim_viz_helper")
    VizHelper(node, opts.uavs, opts.goal)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
