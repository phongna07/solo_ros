#!/usr/bin/env python3
"""Demo scenario: the fleet flies from the start line to (30, 0) past two pillars. PASS/FAIL.

    bash sim/run.sh scenario [--interactive] [--timeout 120]

1. Wait until every link reports the shared origin (origin_ready), on the ground, disarmed.
2. Virtual pilots (SITL serial1) arm and take off, one altitude per UAV (2.0 / 2.7 / 3.4 m),
   then LOITER with centred sticks, as the RC pilots do in the field.
3. Multi-UAV: the unmodified swarm_commander node is driven key by key: G (STOP + GUIDED),
   p 30,0 (world goal on /target/ground_truth), m (START on /swarm/mission_cmd once
   swarm_gate.preflight reports ALL READY). One UAV: GUIDED, goal, /mpc/enable (mpc_setpoint flow).
   --interactive stops after step 2: run `sim/run.sh commander` and press the keys yourself.
4. Metrics from Gazebo ground truth (metrics.py); RESULT: OK / FAILED / INVALID (RTF < --min-rtf).
   Arrival times and --timeout are simulated seconds (/sim/clock).
   Summary: runs/sim/gcs/scenario/<date_time>.json
"""
import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import SetBool

from metrics import MIN_RTF, Metrics
from pilot import Pilot

START_ATTEMPTS = 3

CONFIG = "/sim/config"
ALTITUDES = (2.0, 2.7, 3.4)


def log(text):
    print(f"[scenario {time.strftime('%H:%M:%S')}] {text}", flush=True)


def load_args(uavs):
    suffix = "_1" if uavs == 1 else ""
    sys.argv = ["line_avoid", "--fleet", f"{CONFIG}/sim_fleet{suffix}.yaml",
                "--scenario", f"{CONFIG}/sim_field{suffix}.yaml",
                "--settings", f"{CONFIG}/sim_settings.yaml"]
    from solo_mpc_hardware.ros_utils import arguments
    args, _ = arguments("sim scenario")
    return args


class Observer:
    """Ground truth, simulation clock and controller status for the metrics."""

    def __init__(self, node, names, uavs):
        self.node = node
        self.metrics = None
        self.clock_samples = []      # (wall, sim) from scenario start, for RTF on every exit path
        self.status = {}
        self.ground_truth_seen = False
        for i, name in enumerate(names):
            node.create_subscription(PoseStamped, f"/sim/{name}/ground_truth",
                                     lambda m, n=name: self.pose(n, m), 10)
            uav = f"uav{i + 1}"
            topic = "/mpc/status" if uavs == 1 else f"/{uav}/mpc/status"
            node.create_subscription(String, topic, lambda m, u=uav, n=name: self.on_status(u, n, m), 10)
        node.create_subscription(Clock, "/sim/clock", self.clock, 10)

    def pose(self, name, msg):
        self.ground_truth_seen = True
        if self.metrics:
            p = msg.pose.position
            # Gazebo stamps the pose with sim time; anything else (unset, wall) via /sim/clock.
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if not 0.0 < t < 1e8:
                t = self.metrics.sim_at(time.time())
            if t is not None:
                self.metrics.pose(name, t, p.x, p.y, p.z)

    def on_status(self, uav, name, msg):
        try:
            record = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(record, dict):
            return
        self.status[uav] = record
        if self.metrics:
            # The record's own wall time: queued pre-START cycles must not count.
            self.metrics.status(uav, name, record, record.get("wall", time.time()))

    def clock(self, msg):
        wall, sim = time.time(), msg.clock.sec + msg.clock.nanosec * 1e-9
        self.clock_samples.append((wall, sim))     # shared with Metrics

    def rtf(self, since=0.0):
        window = [(w, s) for w, s in self.clock_samples if w >= since]
        if len(window) < 2 or window[-1][0] - window[0][0] < 1.0:
            return None
        return (window[-1][1] - window[0][1]) / (window[-1][0] - window[0][0])


class Scenario:
    def __init__(self, opts):
        self.opts = opts
        self.uavs = opts.uavs
        self.names = [f"solo{i + 1}" for i in range(self.uavs)]
        self.args = load_args(self.uavs)
        rclpy.init()
        self.exe = SingleThreadedExecutor()
        self.node = rclpy.create_node("sim_scenario")
        self.exe.add_node(self.node)
        self.observer = Observer(self.node, self.names, self.uavs)
        self.commander = None
        self.links = {}
        if self.uavs > 1:
            from solo_bridge.swarm_commander import SwarmCommander
            self.commander = SwarmCommander(self.args)
            self.exe.add_node(self.commander)
            self.links = self.commander.links
        else:
            self.node.create_subscription(String, "/mpc/link_status",
                                          lambda m: self.links.update(uav1=json.loads(m.data)), 10)
        self.pilots = []
        self.start_attempts = 1

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.exe.spin_once(timeout_sec=0.01)

    def wait(self, predicate, timeout, what, every=5.0):
        end = time.monotonic() + timeout
        next_log = time.monotonic() + every
        while time.monotonic() < end:
            if predicate():
                return True
            self.spin(0.05)
            if time.monotonic() >= next_log:
                next_log = time.monotonic() + every
                log(f"waiting: {what}")
        return False

    def uav_names(self):
        return [f"uav{i + 1}" for i in range(self.uavs)]

    # ------------------------------------------------------------ phases
    def origin(self):
        ok = self.wait(lambda: all(self.links.get(u, {}).get("origin_ready") for u in self.uav_names()),
                       180, "origin_ready on every link (DISARM, fresh fixes)")
        if not ok:
            raise RuntimeError(f"origin not ready: { {u: self.links.get(u, {}).get('origin_ready') for u in self.uav_names()} }")
        log(f"origin ready: {self.links['uav1'].get('origin_id')}")

    def takeoff(self):
        errors = []

        def fly(i, name):
            try:
                pilot = Pilot(self.opts.gz_ip, i, name)
                self.pilots.append(pilot)
                pilot.takeoff(ALTITUDES[i] if self.uavs > 1 else 3.0)
            except Exception as exc:
                errors.append(f"{name}: {exc}")

        threads = [threading.Thread(target=fly, args=(i, n)) for i, n in enumerate(self.names)]
        for t in threads:
            t.start()
        while any(t.is_alive() for t in threads):
            self.spin(0.1)
        if errors:
            raise RuntimeError("; ".join(errors))

    def start_swarm(self):
        c = self.commander
        goal = ",".join(f"{v:g}" for v in self.opts.goal)

        def all_guided():
            return all(self.links.get(u, {}).get("mode") == "GUIDED" for u in self.uav_names())

        from solo_bridge.swarm_gate import airborne

        def all_green():
            # What the operator sees before pressing G: every link fresh, armed, airborne.
            timeout = c.args.settings_data["state_timeout_sim"]
            return all(airborne(c.links.get(n, {}), c.now(), timeout) for n in c.args.names)

        for _ in range(5):
            self.wait(lambda: all(cl.service_is_ready() for cl in c.mode_clients.values())
                      and len(c.mode_clients) == self.uavs, 20, "bridge set_mode services")
            self.wait(all_green, 30, "every link fresh and airborne")
            c.key(ord("G"))
            log(f"G: {c.notice}")
            if self.wait(all_guided, 8, "GUIDED on every UAV"):
                break
        else:
            raise RuntimeError(f"GUIDED not reached: {c.notice}")
        c.key(ord("p"))
        for ch in goal:
            c.key(ord(ch))
        c.key(10)
        log(f"p {goal}: {c.notice}")
        issues = {}

        def ready():
            nonlocal issues
            issues = c.gate(c.now())
            return not issues

        # Like an operator: press m again when START is cancelled or unconfirmed (lossy link).
        for attempt in range(1, START_ATTEMPTS + 1):
            if not self.wait(ready, 90, "ALL READY", every=5.0):
                raise RuntimeError(f"START gated: {issues}")
            log(f"ALL READY -> m (START, attempt {attempt})")
            c.key(ord("m"))
            t_start = c.start
            if t_start is None:
                log(f"START refused: {c.notice}")
                continue
            self.wait(lambda: c.start is None, 3, "START confirmation")
            log(c.notice)
            if "confirmed" in c.notice:
                self.start_attempts = attempt
                return t_start
            if any(link.get("enabled") for link in self.links.values()):
                # Partial handover: stop every UAV before trying again.
                c.stop("scenario: partial START")
                self.spin(2.0)
        raise RuntimeError(f"START not confirmed in {START_ATTEMPTS} attempts: {c.notice}")

    def start_single(self):
        from solo_interfaces.srv import SetMode
        from solo_mpc_hardware.ros_utils import pose_message

        mode = self.node.create_client(SetMode, "/solo1/set_mode")
        enable = self.node.create_client(SetBool, "/mpc/enable")
        goal_pub = self.node.create_publisher(PoseStamped, "/target/ground_truth", 10)
        point = [*self.opts.goal, self.args.settings_data["target_height"]]
        self.node.create_timer(0.1, lambda: goal_pub.publish(
            pose_message(point, self.node.get_clock().now().to_msg())))

        def call(client, request):
            self.wait(client.service_is_ready, 20, f"service {client.srv_name}")
            future = client.call_async(request)
            self.wait(future.done, 10, f"{client.srv_name} response")
            return future.result()

        result = call(mode, SetMode.Request(mode="GUIDED"))
        log(f"GUIDED: {result.success} {result.message}")
        status = self.observer.status
        settings = self.args.settings_data
        if not self.wait(lambda: status.get("uav1", {}).get("reason") == "ready"
                         and self.links["uav1"].get("enable_problem") is None
                         and isinstance(self.links["uav1"].get("trajectory_stamp"), float)
                         and time.time() - self.links["uav1"]["trajectory_stamp"] < settings["command_timeout_sim"],
                         90, "controller ready + fresh trajectory"):
            raise RuntimeError(f"not ready: controller={status.get('uav1', {}).get('reason')} "
                               f"link={self.links['uav1'].get('enable_problem')}")
        t_start = time.time()
        result = call(enable, SetBool.Request(data=True))
        log(f"/mpc/enable: {result.success} {result.message}")
        if not result.success:
            raise RuntimeError(result.message)
        return t_start

    def stop(self):
        try:
            if self.commander:
                self.commander.stop("scenario end")
                self.commander.key(ord("H"))
            else:
                enable = self.node.create_client(SetBool, "/mpc/enable")
                if enable.service_is_ready():
                    enable.call_async(SetBool.Request(data=False))
            self.spin(1.0)
        finally:
            for pilot in self.pilots:
                try:
                    pilot.land()
                except Exception as exc:
                    log(f"{pilot.name} land: {exc}")

    def rtf_probe(self, seconds=10.0):
        """Refuse to fly when Gazebo cannot keep real time (sim_plan: RTF < 0.95 is INVALID)."""
        t0 = time.time()
        self.spin(seconds)
        rtf = self.observer.rtf(t0)
        log(f"pre-flight RTF over {seconds:.0f} s: {rtf if rtf is None else round(rtf, 3)}")
        if rtf is None or rtf < self.opts.min_rtf:
            text = f"pre-flight RTF {rtf if rtf is None else round(rtf, 3)} < {self.opts.min_rtf}"
            if self.opts.interactive:          # not scored: warn and fly anyway
                log(f"WARNING: {text}")
                return
            raise RuntimeError(text)

    def run(self):
        summary = {"uavs": self.uavs, "net": self.opts.net, "cpu": self.opts.cpu,
                   "goal": self.opts.goal, "timeout_s": self.opts.timeout,
                   "min_rtf": self.opts.min_rtf}
        t_run = time.time()
        try:
            self.origin()
            self.rtf_probe()
            self.takeoff()
            if self.opts.interactive:
                log("airborne. Now: bash sim/run.sh commander -> G, p 30,0 Enter, m. "
                    "Pilots hold the sticks centred until Ctrl+C (then LAND).")
                try:
                    while True:
                        self.spin(1.0)
                except KeyboardInterrupt:
                    pass
                return 0
            if not self.observer.ground_truth_seen:
                self.wait(lambda: self.observer.ground_truth_seen, 10, "Gazebo ground truth")
            t_start = self.start_swarm() if self.uavs > 1 else self.start_single()
            summary["start_attempts"] = self.start_attempts
            metrics = Metrics(self.names, self.opts.goal, t_start, self.observer.clock_samples,
                              self.opts.min_rtf)
            self.observer.metrics = metrics
            # The timeout is in simulated seconds; the wall budget allows for the slowest valid RTF.
            self.wait(lambda: metrics.done() or (metrics.elapsed_sim() or 0.0) > self.opts.timeout,
                      self.opts.timeout / self.opts.min_rtf + max(0.0, t_start - time.time()) + 5.0,
                      "arrival of every UAV", every=10.0)
            self.spin(1.0)
            summary.update(metrics.summary(self.opts.timeout))
        except Exception as exc:
            summary.update(result="FAILED", failures=[f"scenario: {exc}"])
            # A setup failure under a slow simulation (stretched heartbeats, link timeouts)
            # says nothing about the controller: such a run is INVALID, not FAILED.
            rtf = self.observer.rtf(t_run)
            summary["rtf"] = None if rtf is None else round(rtf, 3)
            if rtf is None or rtf < self.opts.min_rtf:
                summary["result"] = "INVALID"
                summary["failures"].insert(0, f"Gazebo RTF over the run {summary['rtf']} < {self.opts.min_rtf}")
        finally:
            self.observer.metrics = None        # landing is not part of the scored run
            self.stop()
        # The FC must keep its 400 Hz loop and 5 Hz GPS in simulated time (an unsuitable physics
        # step does not): otherwise the FC is not the Solo's, and the run is INVALID.
        slow = {p.name: p.slow_loop for p in self.pilots if p.slow_loop}
        if slow:
            summary["result"] = "INVALID"
            summary.setdefault("failures", []).insert(0, f"FC reports a simulation fault: {slow}")
        out = Path("/ros2_ws/runs/scenario")
        out.mkdir(parents=True, exist_ok=True)
        path = out / f"{time.strftime('%Y%m%d_%H%M%S')}.json"
        path.write_text(json.dumps(summary, indent=2) + "\n")
        print(json.dumps(summary, indent=2))
        print(f"summary: runs/sim/gcs/scenario/{path.name}")
        print(f"RESULT: {summary['result']}")
        return 0 if summary["result"] == "OK" else 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--uavs", type=int, default=3)
    parser.add_argument("--gz-ip", required=True)
    parser.add_argument("--net", default="ideal")
    parser.add_argument("--cpu", default="off")
    parser.add_argument("--goal", type=lambda s: [float(v) for v in s.split(",")], default=[30.0, 0.0])
    parser.add_argument("--timeout", type=float, default=120.0, help="simulated seconds")
    parser.add_argument("--min-rtf", type=float, default=MIN_RTF,
                        help=f"below this Gazebo RTF a run is INVALID (default {MIN_RTF}; sim_plan: 0.95)")
    parser.add_argument("--interactive", action="store_true")
    opts = parser.parse_args()
    scenario = Scenario(opts)
    code = 1
    try:
        code = scenario.run()
    finally:
        for pilot in scenario.pilots:
            pilot.close()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
