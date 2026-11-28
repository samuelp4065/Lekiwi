"""
LeKiwi omni-wheel base: drive forward/back and turn, with safety limits.

    base = Base(bus, cfg["base"])
    base.enable()                 # checks wheel mode, zero speed, holding power on
    base.drive(0.05, 10)          # 0.05 m/s forward, turning 10 deg/s (CCW = positive)
    base.stop()
    base.disable()                # zero speed + holding power off (wheels roll freely)

Safety:
  - only IDs 7, 8, 9, and only if they are in wheel mode
  - speed/turn limits and a gentle speed ramp
  - a watchdog thread stops the wheels if drive() isn't called for `watchdog` seconds
    (for example if the main loop hangs)

Geometry (same as LeRobot's LeKiwi): wheels at 150°, -90°, 30° (left, back, right),
wheel radius 0.05 m, 0.125 m from the center.
"""
import math
import signal
import threading
import time

from config import WHEEL_IDS
from robot.servo_bus import ADDR_ACCEL, ADDR_OPERATING_MODE

WHEEL_MODE = 1
STEPS_PER_DEG = 4096 / 360.0


class Base:
    def __init__(self, bus, cfg):
        ids = cfg["wheel_ids"]
        self.ids = [ids["left"], ids["back"], ids["right"]]
        if set(self.ids) != WHEEL_IDS:
            raise ValueError(f"wheel IDs must be {sorted(WHEEL_IDS)}, got {self.ids}")
        self.bus = bus
        self.cfg = cfg
        self.angles = [math.radians(a) for a in (150, -90, 30)]
        self.enabled = False
        self.vx = 0.0          # current commanded forward speed, m/s
        self.wz = 0.0          # current commanded turn rate, deg/s (CCW positive)
        self._last_raw = None
        self._last_cmd = 0.0
        self.link_dropped = False   # set if the USB link dropped while we owned the wheels
        self._lock = threading.RLock()
        self._running = True
        bus.on_reconnect.append(self._on_reconnect)
        self._watchdog = threading.Thread(target=self._watch, name="wheel-watchdog", daemon=True)
        self._watchdog.start()

    # ---- maths -------------------------------------------------------------
    def wheel_speeds(self, vx, wz_deg):
        """Body motion → raw wheel speeds (steps/s), scaled down if any is too fast."""
        r, R = self.cfg["wheel_radius"], self.cfg["base_radius"]
        wz = math.radians(wz_deg)
        raw = []
        for a in self.angles:
            linear = math.cos(a) * vx + R * wz                     # wheel rim speed, m/s
            raw.append(math.degrees(linear / r) * STEPS_PER_DEG)
        biggest = max(abs(v) for v in raw)
        limit = self.cfg["max_raw"]
        if biggest > limit:
            raw = [v * limit / biggest for v in raw]
        return [int(round(v)) for v in raw]

    # ---- control -----------------------------------------------------------
    def check(self):
        for sid in self.ids:
            mode = self.bus.read_byte(sid, ADDR_OPERATING_MODE)
            if mode is None:
                raise RuntimeError(f"wheel ID {sid} does not answer - check power and wiring")
            if mode != WHEEL_MODE:
                raise RuntimeError(f"wheel ID {sid} is in mode {mode}, not wheel mode - refusing")

    def enable(self):
        self.check()
        with self._lock:
            for sid in self.ids:
                self.bus.set_wheel_speed(sid, 0)          # zero speed *before* power on
                self.bus.write_byte(sid, ADDR_ACCEL, self.cfg["wheel_accel"])
                self.bus.set_torque(sid, True)
            self.vx = self.wz = 0.0
            self._last_raw = [0, 0, 0]
            self._last_cmd = time.time()
            self.enabled = True
            self.link_dropped = False

    def drive(self, vx, wz_deg, dt=None):
        """Request forward speed vx (m/s, >= -max) and turn rate wz (deg/s, CCW +).
        Limited to max_speed / max_turn and ramped by max_accel / max_turn_accel."""
        if not self.enabled:
            return
        c = self.cfg
        vx = max(-c["max_speed"], min(c["max_speed"], vx))
        wz_deg = max(-c["max_turn"], min(c["max_turn"], wz_deg))
        now = time.time()
        with self._lock:
            step = (now - self._last_cmd) if dt is None else dt
            step = min(max(step, 0.0), 0.2)
            self.vx = _approach(self.vx, vx, c["max_accel"] * step)
            self.wz = _approach(self.wz, wz_deg, c["max_turn_accel"] * step)
            self._send(self.wheel_speeds(self.vx, self.wz))
            self._last_cmd = now

    def stop(self):
        with self._lock:
            self.vx = self.wz = 0.0
            for _ in range(2):                                 # twice, in case one is lost
                for sid in self.ids:
                    self.bus.set_wheel_speed(sid, 0)
            self._last_raw = [0, 0, 0]
            self._last_cmd = time.time()

    def disable(self):
        """Stop and turn holding power off (wheels roll freely, nothing can drive them)."""
        self.stop()
        with self._lock:
            for sid in self.ids:
                self.bus.set_torque(sid, False)
            self.enabled = False

    def close(self):
        self._running = False
        try:
            self.disable()
        except ConnectionError as e:
            print("WARNING: could not confirm the wheels stopped:", e)
        finally:
            self._watchdog.join(timeout=1.0)
            if self._on_reconnect in self.bus.on_reconnect:
                self.bus.on_reconnect.remove(self._on_reconnect)

    def _on_reconnect(self):
        """Called by the bus right after the USB link came back. The servos kept
        their last speed while it was gone, so stop them *now* and turn wheel power
        off. Driving stays off until enable() is called again.
        (Doesn't take self._lock: another thread may hold it while waiting for the bus.)"""
        self.enabled = False
        self.link_dropped = True
        self.vx = self.wz = 0.0
        self._last_raw = [0, 0, 0]
        for _ in range(2):
            for sid in self.ids:
                self.bus.set_wheel_speed(sid, 0)
        for sid in self.ids:
            self.bus.set_torque(sid, False)
        print("WARNING: servo USB link dropped and came back - wheels stopped and released")
        return True                           # don't retry the interrupted command

    # ---- internals ----------------------------------------------------------
    def _send(self, raw):
        if raw != self._last_raw:
            for sid, v in zip(self.ids, raw):
                if not self.enabled:          # link dropped mid-way: stop writing speeds
                    return
                self.bus.set_wheel_speed(sid, v)
            self._last_raw = raw

    def _watch(self):
        while self._running:
            time.sleep(0.05)
            if (self.enabled and (self.vx or self.wz)
                    and time.time() - self._last_cmd > self.cfg["watchdog"]):
                self.stop()


def exit_cleanly_on_signals():
    """Make `kill`, closing the terminal, etc. raise SystemExit, so `finally:`
    blocks run and the wheels get stopped. (By default Python just dies on
    SIGTERM/SIGHUP and the wheels would keep their last speed.)"""
    def handler(signum, frame):
        raise SystemExit(f"stopped by signal {signal.Signals(signum).name}")
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, handler)


def _approach(current, target, max_change):
    if target > current:
        return min(target, current + max_change)
    return max(target, current - max_change)
