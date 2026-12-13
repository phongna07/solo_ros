"""Virtual pilot on SITL serial1 (tcp:<gz>:5762 + 10 i): what the RC pilot does in the field.

It arms, takes off in GUIDED, switches to LOITER and holds the sticks centred (RC override at
2 Hz) as long as it is connected: SITL's simulated transmitter idles the throttle at 1000 us,
which in LOITER would descend. The ROS stack never sees this link (only the bridge on serial0).
"""
import threading
import time

from pymavlink import mavutil

mav = mavutil.mavlink


# FC messages that only an unsuitable physics step produced on the lab PC (line_2obs.sdf):
# FC loop below 400 Hz (2 / 2.5 ms), GPS samples off the 200 ms grid (1.5 ms).
SIM_FAULTS = ("Main loop slow", "GPS 1: not healthy")


class Pilot:
    def __init__(self, gz_ip, instance, name=None):
        self.name = name or f"solo{instance + 1}"
        self.url = f"tcp:{gz_ip}:{5762 + 10 * instance}"
        end = time.monotonic() + 60.0          # SITL listens only after Gazebo has loaded
        while True:
            try:
                self.link = mavutil.mavlink_connection(self.url, source_system=255,
                                                       source_component=190, autoreconnect=True)
                break
            except ConnectionRefusedError:
                if time.monotonic() > end:
                    raise
                time.sleep(1.0)
        self.lock = threading.Lock()
        self.state = {}
        self.sticks = False
        self.throttle = 1500
        self.slow_loop = None        # first FC text showing a bad physics step (SIM_FAULTS) -> INVALID
        self.running = True
        hb = self.link.wait_heartbeat(timeout=30)
        if hb is None:
            raise TimeoutError(f"{self.name}: no heartbeat on {self.url}")
        self.target = (self.link.target_system, self.link.target_component)
        with self.lock:
            self.link.mav.request_data_stream_send(*self.target, mav.MAV_DATA_STREAM_ALL, 10, 1)
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def log(self, text):
        print(f"[pilot {self.name}] {text}", flush=True)

    def _loop(self):
        next_tx = 0.0
        while self.running:
            msg = self.link.recv_match(blocking=True, timeout=0.1)
            now = time.monotonic()
            if msg is not None and msg.get_srcSystem() == self.target[0]:
                kind = msg.get_type()
                if kind == "HEARTBEAT" and msg.get_srcComponent() == mav.MAV_COMP_ID_AUTOPILOT1:
                    self.state["mode"] = mavutil.mode_mapping_acm.get(msg.custom_mode, "UNKNOWN")
                    self.state["armed"] = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
                elif kind == "GLOBAL_POSITION_INT":
                    self.state.update(alt=msg.relative_alt / 1000, vx=msg.vx / 100, vy=msg.vy / 100,
                                      vz=msg.vz / 100, pos_time=now)
                elif kind == "STATUSTEXT":
                    self.log(f"FC: {msg.text}")
                    if any(f in msg.text for f in SIM_FAULTS) and self.slow_loop is None:
                        self.slow_loop = msg.text
                elif kind == "COMMAND_ACK":
                    self.state[f"ack_{msg.command}"] = (msg.result, now)
            if now >= next_tx:
                next_tx = now + 0.5
                with self.lock:
                    self.link.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                    if self.sticks:
                        # Roll, pitch, yaw centred. Throttle mid holds height in LOITER; low (1000)
                        # while arming, since ArduCopter refuses to arm with the throttle up.
                        self.link.mav.rc_channels_override_send(*self.target, 1500, 1500, self.throttle, 1500,
                                                                0, 0, 0, 0)

    def command(self, cmd, *params, timeout=3.0):
        key = f"ack_{cmd}"
        self.state.pop(key, None)
        p = list(params) + [0] * (7 - len(params))
        with self.lock:
            self.link.mav.command_long_send(*self.target, cmd, 0, *p)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if key in self.state:
                return self.state[key][0] == mav.MAV_RESULT_ACCEPTED
            time.sleep(0.02)
        return False

    def wait(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate(self.state):
                return True
            time.sleep(0.05)
        return False

    def set_mode(self, mode, timeout=5.0):
        mode_id = self.link.mode_mapping()[mode]
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.command(mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id)
            if self.wait(lambda s: s.get("mode") == mode, 1.0):
                return
        raise RuntimeError(f"{self.name}: mode {mode} refused")

    def arm(self, timeout=120.0):
        """Retries until the pre-arm checks (EKF, GPS) pass, as a pilot waits for green LEDs."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1) and self.wait(
                    lambda s: s.get("armed"), 2.0):
                return
            time.sleep(2.0)
        raise RuntimeError(f"{self.name}: arming refused for {timeout:.0f} s")

    def takeoff(self, altitude, hold="LOITER", timeout=40.0):
        """GUIDED, arm, climb to altitude (m above home), then hold in `hold` with centred sticks."""
        self.wait(lambda s: "mode" in s and "alt" in s, 20.0)
        self.throttle, self.sticks = 1000, True
        self.set_mode("GUIDED")
        self.arm()
        if not self.command(mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, altitude):
            raise RuntimeError(f"{self.name}: takeoff refused")
        if not self.wait(lambda s: s.get("alt", 0) >= 0.95 * altitude, timeout):
            raise RuntimeError(f"{self.name}: takeoff to {altitude} m not reached")
        self.throttle = 1500          # GUIDED ignores the sticks; centre them before LOITER
        time.sleep(1.0)
        if hold:
            self.set_mode(hold)
        self.log(f"airborne at {self.state['alt']:.2f} m, {self.state['mode']}")

    def land(self):
        self.throttle, self.sticks = 1500, True
        self.set_mode("LAND")

    def close(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.link.close()
