"""Scenario metrics from Gazebo ground truth, independent of the flight stack (no ROS imports).

Times are scored in simulated seconds: with RTF < 1 the vehicles cover the same distance in more
wall time, so arrival and the timeout are measured on /sim/clock. Poses carry their Gazebo (sim)
stamp; START and controller records carry wall time and are mapped through the clock samples.
"""
import bisect
import math

PILLARS = ((10.0, 0.0), (20.0, 1.5))   # sim/gz/worlds/line_2obs.sdf
PILLAR_RADIUS = 0.4
UAV_RADIUS = 0.40                      # ROBOT_RADIUS of solo.yaml: Iris prop tips 0.383 m
MOVING_SPEED = 0.2                     # m/s: "started moving" after START

# PASS thresholds (docs/sim_plan.md, Phase 3)
MIN_UAV_DISTANCE = 1.0
MIN_PILLAR_CLEARANCE = 0.5
GOAL_RADIUS = 3.0
# sim_plan asks for RTF >= 0.95. Lowered to 0.80 by the user's decision (2026-12-13): 3 UAVs reach
# only ~0.87-0.89 on the lab PC at the 1.25 ms step (sim/README.md). Override: run.sh SIM_MIN_RTF.
MIN_RTF = 0.80


class Metrics:
    def __init__(self, names, goal, start_wall, clock, min_rtf=MIN_RTF):
        self.names = list(names)
        self.goal = goal
        self.start = start_wall        # wall time of START (commander t_start)
        self.start_sim = None          # its simulated time, once /sim/clock has passed it
        self.min_rtf = min_rtf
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
        self.clock = clock             # (wall, sim) pairs, shared with the observer, wall-ordered

    def sim_at(self, wall):
        """Simulated time at a wall instant, interpolated between /sim/clock samples."""
        c = self.clock
        if not c:
            return None
        i = bisect.bisect_left(c, (wall, -math.inf))
        if i == 0:
            return c[0][1] - (c[0][0] - wall)
        if i == len(c):
            (w0, s0), (w1, s1) = c[max(0, i - 2)], c[i - 1]
            rate = (s1 - s0) / (w1 - w0) if w1 > w0 else 1.0
            return s1 + (wall - w1) * rate
        (w0, s0), (w1, s1) = c[i - 1], c[i]
        return s0 + (s1 - s0) * (wall - w0) / (w1 - w0) if w1 > w0 else s1

    def started(self):
        """Simulated START time, fixed once the clock has run past the wall START."""
        if self.start_sim is None and self.clock and self.clock[-1][0] >= self.start:
            self.start_sim = self.sim_at(self.start)
        return self.start_sim

    def elapsed_sim(self):
        start = self.started()
        return None if start is None else self.clock[-1][1] - start

    def pose(self, name, t, x, y, z):
        """Ground-truth pose; t = simulated time (Gazebo stamp)."""
        if name not in self.speed:
            return
        old = self.last.get(name)
        if old and t - old[0] >= 0.1:
            self.speed[name] = math.hypot(x - old[1], y - old[2]) / (t - old[0])
            self.last[name] = (t, x, y, z)
        elif not old:
            self.last[name] = (t, x, y, z)
        self.positions[name] = (x, y, z)
        start = self.started()
        if start is None or t < start:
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

    def rtf(self):
        window = [(w, s) for w, s in self.clock if w >= self.start]
        if len(window) < 2 or window[-1][0] - window[0][0] < 1.0:
            return None
        return (window[-1][1] - window[0][1]) / (window[-1][0] - window[0][0])

    def done(self):
        return set(self.arrived_at) == set(self.names)

    def summary(self, timeout):
        rtf = self.rtf()
        start = self.started() or 0.0
        arrival = {n: round(self.arrived_at[n] - start, 1) for n in self.arrived_at}
        moving = {n: round(self.moving_at[n] - start, 2) for n in self.moving_at}
        skew = (max(moving.values()) - min(moving.values())) if len(moving) == len(self.names) else None
        failures = []
        if self.min_pair[0] < MIN_UAV_DISTANCE and len(self.names) > 1:
            failures.append(f"UAV distance {self.min_pair[0]:.2f} m < {MIN_UAV_DISTANCE}")
        if self.min_clearance[0] < MIN_PILLAR_CLEARANCE:
            failures.append(f"pillar clearance {self.min_clearance[0]:.2f} m < {MIN_PILLAR_CLEARANCE}")
        late = [n for n in self.names if n not in arrival or arrival[n] > timeout]
        if late:
            failures.append(f"not within {GOAL_RADIUS} m of the goal in {timeout:.0f} sim s: {', '.join(late)}")
        if rtf is None or rtf < self.min_rtf:
            result = "INVALID"
            failures.insert(0, f"Gazebo RTF {rtf if rtf is None else round(rtf, 3)} < {self.min_rtf}")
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
            "min_rtf": self.min_rtf,
            "time_base": "sim",
        }
