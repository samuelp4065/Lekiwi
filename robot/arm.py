"""
Safe control of one arm joint for the follower. Never used for the wheels.

    joint = Joint(bus, "pan", cfg["pan"])
    joint.hold_here()        # checks, then holds the current position (no jump)
    joint.move_by(+20)       # clamped to the joint's min/max from config.json
"""
import time

from config import ARM_IDS, WHEEL_IDS
from robot.servo_bus import ADDR_OPERATING_MODE, ADDR_TORQUE_ENABLE

POSITION_MODE = 0


class Joint:
    def __init__(self, bus, name, cfg, speed=800, accel=40):
        sid = cfg["id"]
        if sid in WHEEL_IDS or sid not in ARM_IDS:
            raise ValueError(f"{name}: ID {sid} is not an arm joint - refusing to control it")
        self.bus = bus
        self.name = name
        self.id = sid
        self.min, self.max = cfg["min"], cfg["max"]
        self.sign = cfg["sign"]
        self.px_per_count = cfg["px_per_count"]
        self.forward = cfg.get("forward")     # pan only: position facing the robot's front
        self.speed, self.accel = speed, accel
        self.goal = None

    def __str__(self):
        return f"{self.name} (ID {self.id})"

    def position(self):
        return self.bus.read_position(self.id)

    def torque_enabled(self):
        return self.bus.read_byte(self.id, ADDR_TORQUE_ENABLE) == 1

    def check(self):
        """Servo answers, is in position mode and inside its limits. Returns position."""
        mode = self.bus.read_byte(self.id, ADDR_OPERATING_MODE)
        if mode is None:
            raise RuntimeError(f"{self} does not answer - check power and wiring")
        if mode != POSITION_MODE:
            raise RuntimeError(f"{self} is in mode {mode}, not position mode - refusing to move it")
        pos = self.position()
        if pos is None:
            raise RuntimeError(f"{self}: could not read its position")
        if not self.min <= pos <= self.max:
            raise RuntimeError(
                f"{self} is at {pos}, outside its limits {self.min}-{self.max}. "
                "Move it inside with tools/teleop.py, or change the limits in config.json")
        return pos

    def hold_here(self):
        """Hold the current position: set the goal to where it is, *then* turn holding
        power on, so the joint can't jump to an old goal."""
        pos = self.check()
        self.bus.set_position(self.id, pos, self.speed, self.accel)
        self.bus.set_torque(self.id, True)
        self.goal = pos
        return pos

    def move_to(self, target, speed=None):
        target = max(self.min, min(self.max, int(round(target))))
        if target != self.goal:
            self.bus.set_position(self.id, target, speed or self.speed, self.accel)
            self.goal = target
        return target

    def move_by(self, delta):
        return self.move_to(self.goal + delta)

    def wait_until_near(self, target, tol=8, timeout=3.0):
        end = time.time() + timeout
        while time.time() < end:
            pos = self.position()
            if pos is not None and abs(pos - target) <= tol:
                return pos
            time.sleep(0.03)
        return self.position()

    def release(self):
        """Holding power off. Careful: a joint carrying weight will drop."""
        self.bus.set_torque(self.id, False)


class Gripper:
    """The gripper as a status light: closed while the object is tracked,
    open while it is lost or being searched for."""

    def __init__(self, bus, cfg):
        sid = cfg["id"]
        if sid in WHEEL_IDS or sid not in ARM_IDS:
            raise ValueError(f"gripper: ID {sid} is not an arm joint")
        self.bus, self.id = bus, sid
        self.positions = {"closed": cfg["closed"], "open": cfg["open"]}
        self.speed = cfg["speed"]
        self.min_hold = cfg["min_hold"]       # s; ignore flickers shorter than this
        self.state = None
        self._since = 0.0

    def check(self):
        mode = self.bus.read_byte(self.id, ADDR_OPERATING_MODE)
        if mode is None:
            raise RuntimeError(f"gripper (ID {self.id}) does not answer")
        if mode != POSITION_MODE:
            raise RuntimeError(f"gripper (ID {self.id}) is not in position mode - refusing")

    def show(self, tracking):
        want = "closed" if tracking else "open"
        now = time.time()
        if want == self.state or (self.state is not None and now - self._since < self.min_hold):
            return
        self.bus.set_position(self.id, self.positions[want], self.speed, 50)
        if self.state is None:
            self.bus.set_torque(self.id, True)   # goal is set first, so no surprise jump
        self.state, self._since = want, now
