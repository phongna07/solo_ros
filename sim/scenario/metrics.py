"""Scenario metrics from Gazebo ground truth, independent of the flight stack (no ROS imports).

Fed with wall-clock samples of the model poses, controller status records and simulation clock.
"""
import math

PILLARS = ((10.0, 0.0), (20.0, 1.5))   # sim/gz/worlds/line_2obs.sdf
PILLAR_RADIUS = 0.4
UAV_RADIUS = 0.40                      # ROBOT_RADIUS of solo.yaml: Iris prop tips 0.383 m
MOVING_SPEED = 0.2                     # m/s: "started moving" after START

# PASS thresholds (docs/sim_plan.md, Phase 3)
MIN_UAV_DISTANCE = 1.0
MIN_PILLAR_CLEARANCE = 0.5
GOAL_RADIUS = 3.0
MIN_RTF = 0.95


class Metrics:
    def __init__(self, names, goal, start_wall):
        self.names = list(names)
        self.goal = goal
        self.start = start_wall
        self.last = {}                 # name -> (t, x, y, z)
        self.speed = {n: 0.0 for n in names}
        self.moving_at = {}
        self.arrived_at = {}
        self.min_pair = (math.inf, None)
        self.min_clearance = (math.inf, None)
        self.positions = {}
        self.stop_cycles = {n: 0 for n in names}
        self.failed_cycles = {n: 0 for n in names}
        self.cycles = {n: 0 for n in names}
        self.seen_cycles = set()
        self.clock = []                # (wall, sim) pairs

    def pose(self, name, t, x, y, z):
        if name not in self.speed:
            return
        old = self.last.get(name)
        if old and t - old[0] >= 0.1:
            self.speed[name] = math.hypot(x - old[1], y - old[2]) / (t - old[0])
            self.last[name] = (t, x, y, z)
        elif not old:
            self.last[name] = (t, x, y, z)
        self.positions[name] = (x, y, z)
        if t < self.start:
            return
        if name not in self.moving_at and self.speed[name] > MOVING_SPEED:
            self.moving_at[name] = t
        if name not in self.arrived_at and math.hypot(x - self.goal[0], y - self.goal[1]) <= GOAL_RADIUS:
            self.arrived_at[name] = t
        for cx, cy in PILLARS:
            clearance = math.hypot(x - cx, y - cy) - PILLAR_RADIUS - UAV_RADIUS
            if clearance < self.min_clearance[0]:
                self.min_clearance = (clearance, name)
        for other, (ox, oy, oz) in self.positions.items():
            if other != name:
                d = math.dist((x, y, z), (ox, oy, oz))
                if d < self.min_pair[0]:
                    self.min_pair = (d, f"{min(name, other)}-{max(name, other)}")

    def status(self, uav, name, record, wall):
        """Controller /<uav>/mpc/status: count stop-branch and failed cycles after START."""
        if wall < self.start or not isinstance(record, dict):
            return
        key = (uav, record.get("stamp"))
        if key in self.seen_cycles:
            return
        self.seen_cycles.add(key)
        vehicle = (record.get("vehicles") or {}).get(uav) or {}
        result = str(vehicle.get("result", record.get("reason")))
        self.cycles[name] += 1
        if result.startswith("stop_plan"):
            self.stop_cycles[name] += 1
        elif record.get("reason") != "ready" or not vehicle.get("nominal_ok"):
            self.failed_cycles[name] += 1

    def sim_clock(self, wall, sim):
        self.clock.append((wall, sim))

    def rtf(self):
        window = [(w, s) for w, s in self.clock if w >= self.start]
        if len(window) < 2 or window[-1][0] - window[0][0] < 1.0:
            return None
        return (window[-1][1] - window[0][1]) / (window[-1][0] - window[0][0])

    def done(self):
        return set(self.arrived_at) == set(self.names)

    def summary(self, timeout):
        rtf = self.rtf()
        arrival = {n: round(self.arrived_at[n] - self.start, 1) for n in self.arrived_at}
        moving = {n: round(self.moving_at[n] - self.start, 2) for n in self.moving_at}
        skew = (max(moving.values()) - min(moving.values())) if len(moving) == len(self.names) else None
        failures = []
        if self.min_pair[0] < MIN_UAV_DISTANCE and len(self.names) > 1:
            failures.append(f"UAV distance {self.min_pair[0]:.2f} m < {MIN_UAV_DISTANCE}")
        if self.min_clearance[0] < MIN_PILLAR_CLEARANCE:
            failures.append(f"pillar clearance {self.min_clearance[0]:.2f} m < {MIN_PILLAR_CLEARANCE}")
        late = [n for n in self.names if n not in arrival or arrival[n] > timeout]
        if late:
            failures.append(f"not within {GOAL_RADIUS} m of the goal in {timeout:.0f} s: {', '.join(late)}")
        if rtf is None or rtf < MIN_RTF:
            result = "INVALID"
            failures.insert(0, f"Gazebo RTF {rtf if rtf is None else round(rtf, 3)} < {MIN_RTF}")
        else:
            result = "FAILED" if failures else "OK"
        return {
            "result": result,
            "failures": failures,
            "min_uav_distance_m": None if math.isinf(self.min_pair[0]) else round(self.min_pair[0], 3),
            "min_uav_distance_pair": self.min_pair[1],
            "min_pillar_clearance_m": None if math.isinf(self.min_clearance[0]) else round(self.min_clearance[0], 3),
            "min_pillar_clearance_uav": self.min_clearance[1],
            "arrival_s": arrival,
            "moving_after_start_s": moving,
            # Spread of the first > MOVING_SPEED instants: START time + controller reaction.
            "moving_onset_spread_s": None if skew is None else round(skew, 3),
            "stop_branch_cycles": dict(self.stop_cycles),
            "failed_cycles": dict(self.failed_cycles),
            "controller_cycles": dict(self.cycles),
            "rtf": None if rtf is None else round(rtf, 3),
        }
