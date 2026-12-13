#!/usr/bin/env python3
"""Count which ROS processes discover each other (reproduces docs/audit_2026-12-12.md, section 2).

    python3 dds_peers_check.py --host solo1 --procs 8 --seconds 20

Starts --procs independent rclpy processes. Each publishes "<host>/<i>" at 2 Hz on
/dds_peers_check (RELIABLE) and records every distinct sender it hears. Prints one JSON line:
{"host": ..., "heard": {"solo1/0": [...senders...], ...}}. Run it at the same time in every
container (same ROS_DOMAIN_ID, the Fast DDS profile under test) and compare the counts.
"""
import argparse
import json
import multiprocessing as mp
import time


def worker(host, index, seconds, queue):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node(f"dds_peers_check_{host}_{index}")
    qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
    heard = set()
    node.create_subscription(String, "/dds_peers_check", lambda m: heard.add(m.data), qos)
    pub = node.create_publisher(String, "/dds_peers_check", qos)
    me = f"{host}/{index}"
    node.create_timer(0.5, lambda: pub.publish(String(data=me)))
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    queue.put((me, sorted(heard)))
    node.destroy_node()
    rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", required=True)
    parser.add_argument("--procs", type=int, default=8)
    parser.add_argument("--seconds", type=float, default=20.0)
    args = parser.parse_args()
    queue = mp.Queue()
    procs = [mp.Process(target=worker, args=(args.host, i, args.seconds, queue))
             for i in range(args.procs)]
    for p in procs:
        p.start()
        time.sleep(0.3)        # staggered start, like launch files
    heard = dict(queue.get() for _ in procs)
    for p in procs:
        p.join()
    print(json.dumps({"host": args.host, "heard": heard}))


if __name__ == "__main__":
    main()
