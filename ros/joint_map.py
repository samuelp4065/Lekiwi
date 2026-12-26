"""
Names and units shared by the ROS 2 driver and its clients.

Joint names are those of the SO-101 model (ros/so101_simple.urdf); the wheels are
left_wheel, back_wheel and right_wheel. Angles follow robot/kinematics.py: an arm
joint's 0 is the middle of its calibrated range (arm_model.ranges). The gripper's 0
is the end of its range (arm_model.ranges["6"], the closed end), opening upward.
Wheels: their raw position as an angle, 0 to 2π.
"""
import math

from robot.kinematics import ArmModel

ARM_NAMES = {1: "shoulder_pan", 2: "shoulder_lift", 3: "elbow_flex", 4: "wrist_flex",
             5: "wrist_roll", 6: "gripper"}
RAD_PER_COUNT_ARM = 2 * math.pi / 4095      # LeRobot's convention
RAD_PER_COUNT_WHEEL = 2 * math.pi / 4096


class JointMap:
    def __init__(self, cfg):
        self.model = ArmModel.from_config(cfg)
        ranges = cfg["arm_model"]["ranges"]
        self.gripper_range = tuple(ranges.get("6", (cfg["gripper"]["closed"], cfg["gripper"]["open"])))
        self.names = dict(ARM_NAMES)
        for side, sid in cfg["base"]["wheel_ids"].items():
            self.names[sid] = f"{side}_wheel"
        self.ids = {name: sid for sid, name in self.names.items()}
        self.arm_ids = sorted(ARM_NAMES)
        self.wheel_ids = sorted(cfg["base"]["wheel_ids"].values())
        self.all_ids = sorted(self.names)

    def to_rad(self, sid, count):
        if sid <= 5:
            return math.radians(self.model.count_to_deg(sid - 1, count))
        if sid == 6:
            return (count - self.gripper_range[0]) * RAD_PER_COUNT_ARM
        return count * RAD_PER_COUNT_WHEEL

    def to_count(self, sid, rad):
        if sid <= 5:
            return self.model.deg_to_count(sid - 1, math.degrees(rad))
        if sid == 6:
            return int(round(self.gripper_range[0] + rad / RAD_PER_COUNT_ARM))
        return int(round(rad / RAD_PER_COUNT_WHEEL)) % 4096

    def speed_to_rad(self, sid, steps_per_s):
        return steps_per_s * (RAD_PER_COUNT_ARM if sid <= 6 else RAD_PER_COUNT_WHEEL)

    def speed_to_steps(self, sid, rad_per_s):
        return rad_per_s / (RAD_PER_COUNT_ARM if sid <= 6 else RAD_PER_COUNT_WHEEL)

    def limits_counts(self, sid):
        """(low, high) counts an arm joint may be sent to: the kinematics limits for joints
        1-5 (with the margin), the calibrated range for the gripper."""
        if sid == 6:
            return min(self.gripper_range), max(self.gripper_range)
        lo, hi = self.model.limits_deg()[sid - 1]
        a, b = self.model.deg_to_count(sid - 1, lo), self.model.deg_to_count(sid - 1, hi)
        return min(a, b), max(a, b)
