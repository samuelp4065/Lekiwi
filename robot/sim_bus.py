"""
A simulated servo bus with the same methods as robot.servo_bus.Bus, for trying the
ROS 2 driver and the tools without the robot (python ros/servo_driver.py --sim).

    bus = SimBus()                 # arm at the home pose (tools/home_pose.txt), wheels still
    bus.walls[3] = 2500            # testing: the elbow can't move past count 2500

Arm joints move toward their goal at the commanded speed. The load is a rough
model: gravity on the shoulder and elbow, friction while moving, and a large push
when a joint is held back by a wall. Current follows the load. It is good enough to
see things move and to test the safety stops, not to predict the real arm.
"""
import math
import os
import random
import threading
import time

from robot.servo_bus import ADDR_OPERATING_MODE, ADDR_TORQUE_ENABLE, POS_MAX, POS_MIN

HOME_POSE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                         "tools", "home_pose.txt")
WHEEL_IDS = (7, 8, 9)
MA_PER_LOAD_PERCENT = 20.0      # current = load (%) x this, plus a little idle current


def home_counts():
    pose = {}
    with open(HOME_POSE) as f:
        for line in f:
            if line.startswith("ID ") and ":" in line:
                sid, count = line[3:].split(":")
                pose[int(sid)] = int(count)
    return pose


class SimBus:
    def __init__(self, start=None, noise=0.4):
        self._lock = threading.RLock()
        self.port, self.fd = "simulated", 1
        self.on_reconnect, self.on_close, self.reconnects = [], [], 0
        self.noise = noise
        self.walls = {}                       # sid -> count the joint can't pass
        self.servos = {}
        for sid, pos in (start or home_counts()).items():
            self.servos[sid] = {"pos": float(pos), "set": float(pos), "goal": pos, "speed": 400.0,
                                "torque": 0, "mode": 1 if sid in WHEEL_IDS else 0,
                                "wheel": 0.0, "v": 0.0}
        self._t = time.monotonic()

    # ---- physics ------------------------------------------------------------
    def _step(self):
        now = time.monotonic()
        dt, self._t = min(now - self._t, 0.2), now
        if dt <= 0:
            return
        for sid, s in self.servos.items():
            old = s["pos"]
            if s["mode"] == 1:                      # wheel: spins at its speed when powered
                s["pos"] = (s["pos"] + (s["wheel"] if s["torque"] else 0.0) * dt) % 4096
                s["v"] = s["wheel"] if s["torque"] else 0.0
                continue
            if s["torque"]:
                step = s["speed"] * dt
                s["set"] += max(-step, min(step, s["goal"] - s["set"]))
                new = s["set"]
                wall = self.walls.get(sid)
                if wall is not None:                 # stays on the side it started on
                    if s.get("wall") != wall:
                        s["wall"], s["side"] = wall, 1 if old >= wall else -1
                    if (new - wall) * s["side"] < 0:
                        new = float(wall)
                s["pos"] = new
            s["v"] = (s["pos"] - old) / dt

    def _load_percent(self, sid):
        s = self.servos[sid]
        if not s["torque"] or s["mode"] == 1:
            return 0.0
        angle = (s["pos"] - 2048) / 4096 * 2 * math.pi
        gravity = {2: 18.0, 3: 10.0, 4: 3.0}.get(sid, 1.0) * math.cos(angle)
        friction = 4.0 * (1 if s["v"] > 1 else -1 if s["v"] < -1 else 0)
        push = 1.0 * (s["set"] - s["pos"])           # held back: pushes harder, 1 % per count
        return max(-100.0, min(100.0, gravity + friction + push + random.gauss(0, self.noise)))

    # ---- the Bus methods ----------------------------------------------------
    def ping(self, sid):
        return sid in self.servos

    def scan(self, max_id=20):
        return [i for i in sorted(self.servos) if i <= max_id]

    def read_position(self, sid):
        with self._lock:
            self._step()
            return int(round(self.servos[sid]["pos"])) if sid in self.servos else None

    def read_telemetry(self, sid):
        with self._lock:
            self._step()
            if sid not in self.servos:
                return None
            s, load = self.servos[sid], self._load_percent(sid)
            current = (abs(load) * MA_PER_LOAD_PERCENT + 15.0) if s["torque"] else 0.0
            return {"pos": int(round(s["pos"])), "speed": int(round(s["v"])),
                    "load": int(round(load * 10)), "voltage": 12.1, "temperature": 30,
                    "current": math.copysign(current, load or 1.0)}

    def read_state(self, sid):
        t = self.read_telemetry(sid)
        return None if t is None else (t["pos"], t["speed"], t["load"])

    def read_current(self, sid):
        t = self.read_telemetry(sid)
        return None if t is None else t["current"]

    def read_byte(self, sid, addr):
        with self._lock:
            s = self.servos.get(sid)
            if s is None:
                return None
            return {ADDR_OPERATING_MODE: s["mode"], ADDR_TORQUE_ENABLE: s["torque"]}.get(addr, 0)

    def write_byte(self, sid, addr, value):
        with self._lock:
            if sid in self.servos and addr == ADDR_TORQUE_ENABLE:
                self.set_torque(sid, value)

    def set_torque(self, sid, on):
        with self._lock:
            self._step()
            s = self.servos.get(sid)
            if s is not None:
                if on and not s["torque"]:
                    s["set"] = s["pos"]
                s["torque"] = 1 if on else 0

    def set_position(self, sid, pos, speed=1000, accel=50):
        pos = max(POS_MIN, min(POS_MAX, int(pos)))
        with self._lock:
            self._step()
            s = self.servos.get(sid)
            if s is not None and s["mode"] == 0:
                s["goal"], s["speed"] = pos, float(max(1, speed))
        return pos

    def set_wheel_speed(self, sid, speed):
        with self._lock:
            self._step()
            if sid in self.servos:
                self.servos[sid]["wheel"] = float(speed)

    def close(self):
        callbacks, self.on_close = self.on_close, []
        for callback in callbacks:
            try:
                callback()
            except Exception:
                pass
        self.fd = None
