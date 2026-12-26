"""
Load and save the project settings (config.json).

Every program reads the same file, so limits, directions and gains are set in
one place. Missing keys fall back to DEFAULTS, so an old config.json keeps
working when new settings are added.
"""
import copy
import json
import os

CONFIG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.json")

WHEEL_IDS = {7, 8, 9}        # LeKiwi base wheels (wheel mode) - never command these
ARM_IDS = {1, 2, 3, 4, 5, 6}
JOINT_NAMES = {1: "shoulder pan", 2: "shoulder lift", 3: "elbow flex",
               4: "wrist flex", 5: "wrist roll", 6: "gripper"}

DEFAULTS = {
    "camera": {"index": 0, "width": 640, "height": 480, "rotate": None},
    # min_similarity: how much the box must still look (color-wise) like what you
    # selected, 0..1. Lower it if the object gets marked lost while clearly tracked.
    # reacquire_similarity: stricter threshold for finding the object again after
    # losing it; confirm: sightings in a row needed; search_interval: seconds between
    # searches while lost; max_views: snapshots kept per object ("Add view").
    "tracker": {"type": "CSRT", "scale": 0.5, "min_similarity": 0.45,
                "reacquire_similarity": 0.6, "confirm": 2, "search_interval": 0.3,
                "max_views": 12},
    # Gripper as a status light: closed = object tracked, open = lost / searching.
    # Swap "closed" and "open" if your gripper moves the other way.
    "gripper": {"enabled": True, "id": 6, "closed": 2120, "open": 2800,
                "speed": 1500, "min_hold": 0.4},
    "web": {"port": 8080},
    "control": {
        "deadzone": 0.06,       # ignore errors smaller than this (fraction of half the image)
        "gain": 0.3,            # fraction of the remaining error corrected each frame
        "max_step": 40,         # max counts per frame per joint
        "speed": 800,           # servo speed, steps/s
        "accel": 40,            # servo acceleration, x100 steps/s^2
        "lost_timeout": 3.0,    # seconds without the object before tracking stops
    },
    # Limits are conservative ranges around the saved home pose (tools/home_pose.txt).
    # Widen them after checking the arm can move further without hitting anything.
    # sign / px_per_count are measured by calibration/find_directions.py (None = not measured yet).
    # forward = pan position where the camera looks along the robot's front
    "pan": {"id": 1, "min": 1566, "max": 2566, "sign": None, "px_per_count": 0.94,
            "forward": 2066},
    "tilt": {"id": 4, "min": 1963, "max": 2463, "sign": None, "px_per_count": 0.94},
    "base": {
        "wheel_ids": {"left": 7, "back": 8, "right": 9},
        "wheel_radius": 0.05,     # m (LeKiwi)
        "base_radius": 0.125,     # m, center to wheel (LeKiwi)
        "max_speed": 0.10,        # m/s forward
        "max_turn": 20.0,         # deg/s (faster blurs the image and the tracker can slip)
        "max_accel": 0.15,        # m/s per second (speed ramp)
        "max_turn_accel": 60.0,   # deg/s per second
        "max_raw": 1500,          # hard cap on any wheel's raw speed (steps/s)
        "wheel_accel": 50,        # servo-side ramp, x100 steps/s^2
        "watchdog": 0.5,          # s without a command → wheels stop
        "turn_sign": None,        # measured by calibration/calibrate_base.py
        "turn_gain": 1.2,         # deg/s of turning per degree the arm is off the front
        "turn_deadband": 6.0,     # deg: arm this close to the front → don't turn
        "turn_feedforward": 0.8,  # arm counter-rotates this fraction of each base turn
        "drive_gain": 0.5,        # m/s per unit of "too small" (1 - size/target)
        "size_deadband": 0.12,    # drive only when the object looks >12% smaller than target
        "drive_align": 15.0,      # deg: only drive when the arm points within this of the front
        "allow_reverse": False,   # never back up (camera can't see behind)
    },
    # Collision detector (tools/collision_sweep.py): compares each joint's servo load
    # with the load measured on the same sweep in free air. Loads are in % of full drive power.
    "collision": {
        "joints": [2, 3, 4],      # shoulder lift, elbow flex, wrist flex
        "rate": 27.0,             # samples per second
        "smooth": 8,              # moving average over this many samples (8 at 27 Hz = 0.3 s)
        "jitter": 2,              # timing slack (samples) allowed when measuring the spread
        "n_sigma": 4.0,           # tolerance = floor + n_sigma x free-air spread
        "floor": 4.0,             # smallest tolerance, %
        "confirm": 2,             # samples in a row outside the tolerance → collision
        "max_load": 60.0,         # hard limit on any joint's load, %, always checked
        "passes": 3,              # free-air passes recorded by "learn"
        "speed": 400,             # sweep speed of the joint that moves farthest, steps/s
        "accel": 20,              # x100 steps/s^2
        "pause": 0.5,             # s held at each pose
    },
    # Live current graph in the terminal (tools/current_graph.py, or --graph on
    # arm_follow.py and tools/collision_sweep.py). Read only: it never moves a motor.
    "graph": {
        "ids": [1, 2, 3, 4, 5, 6, 7, 8, 9],   # motors shown, arm 1-6 and wheels 7-9
        "rate": 27.0,             # readings per second
        "smooth": 8,              # average over this many readings
        "seconds": 10.0,          # how much history is on screen
        "scale": 300.0,           # mA at full bar height (grows while a bigger value is shown)
        "jump": 100.0,            # mA above a motor's recent level that turns its graph red
        "port": 8766,             # UDP port on this computer for the graph in another terminal
    },
    # Inverse kinematics (tools/arm_ik.py, robot/kinematics.py). A joint's 0 deg is the middle
    # of its calibrated range, as in LeRobot. "ranges" are this arm's calibrated ranges (counts)
    # from LeRobot's calibration (~/.cache/huggingface/lerobot/calibration/robots/lekiwi/lekiwi.json):
    # after calibrating again with LeRobot, copy the new range_min / range_max here.
    "arm_model": {
        "ranges": {"1": [744, 3464], "2": [823, 3192], "3": [931, 3151],
                   "4": [0, 4095], "5": [0, 4095], "6": [2027, 3575]},   # 6 = gripper
        "margin": 3.0,            # degrees kept away from every joint limit
        # where the fingertips may go, cm: x = forward, y = left, z = up from the arm's base
        "bounds": {"x": [5.0, 45.0], "y": [-35.0, 35.0], "z": [3.0, 45.0]},
        "tip_speed": 3.0,         # cm/s along straight lines
        "joint_speed": 30.0,      # deg/s for joint moves (joints / rest)
        "rate": 25.0,             # goal updates per second while moving
    },
    # ROS 2 driver (ros/servo_driver.py): owns the servo bus, publishes every motor's
    # state and moves the arm on request. Load limit: collision.max_load / confirm.
    "ros": {
        "rate": 30.0,             # readings and goal updates per second
        "max_joint_speed": 90.0,  # deg/s: no arm joint is moved faster than this
        "stop_pause": 1.0,        # s: commands are ignored this long after a load stop
        "diagnostics_rate": 2.0,  # /diagnostics messages per second
    },
}


def _merge(defaults, user):
    out = copy.deepcopy(defaults)
    for key, value in (user or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _merge(out[key], value)
        else:
            out[key] = value
    return out


def validate(cfg):
    """Raise ValueError if the settings could command a wheel or make no sense."""
    for axis in ("pan", "tilt"):
        j = cfg[axis]
        if j["id"] in WHEEL_IDS or j["id"] not in ARM_IDS:
            raise ValueError(f"{axis}: id {j['id']} is not an arm joint (allowed: 1-6)")
        if not 0 <= j["min"] < j["max"] <= 4095:
            raise ValueError(f"{axis}: need 0 <= min < max <= 4095 (got {j['min']}..{j['max']})")
        if j["sign"] not in (None, 1, -1):
            raise ValueError(f"{axis}: sign must be 1, -1 or null")
        if not j["px_per_count"] > 0:
            raise ValueError(f"{axis}: px_per_count must be > 0")
    if cfg["pan"]["id"] == cfg["tilt"]["id"]:
        raise ValueError("pan and tilt must be different joints")
    if not cfg["pan"]["min"] <= cfg["pan"]["forward"] <= cfg["pan"]["max"]:
        raise ValueError("pan.forward must be inside the pan limits")

    g = cfg["gripper"]
    if g["enabled"]:
        if g["id"] not in ARM_IDS or g["id"] in (cfg["pan"]["id"], cfg["tilt"]["id"]):
            raise ValueError("gripper.id must be an arm joint other than pan/tilt")
        if not (0 <= g["closed"] <= 4095 and 0 <= g["open"] <= 4095):
            raise ValueError("gripper.closed / gripper.open must be 0-4095")

    b = cfg["base"]
    ids = b["wheel_ids"]
    if set(ids) != {"left", "back", "right"} or set(ids.values()) != WHEEL_IDS:
        raise ValueError(f"base.wheel_ids must map left/back/right to {sorted(WHEEL_IDS)}")
    if not 0 < b["max_speed"] <= 0.3:
        raise ValueError("base.max_speed must be between 0 and 0.3 m/s")
    if not 0 < b["max_turn"] <= 90:
        raise ValueError("base.max_turn must be between 0 and 90 deg/s")
    if not 0 < b["max_raw"] <= 3000:
        raise ValueError("base.max_raw must be between 0 and 3000")
    if not 0.1 <= b["watchdog"] <= 2.0:
        raise ValueError("base.watchdog must be 0.1-2.0 s")
    if b["turn_sign"] not in (None, 1, -1):
        raise ValueError("base.turn_sign must be 1, -1 or null")

    c = cfg["collision"]
    joints = c["joints"]
    if not joints or len(set(joints)) != len(joints) or any(
            j in WHEEL_IDS or j not in ARM_IDS for j in joints):
        raise ValueError("collision.joints must be different arm joints (IDs 1-6)")
    if not 5 <= c["rate"] <= 100:
        raise ValueError("collision.rate must be 5-100 samples/s")
    if not (isinstance(c["smooth"], int) and 1 <= c["smooth"] <= 50):
        raise ValueError("collision.smooth must be a whole number 1-50")
    if not (isinstance(c["jitter"], int) and 0 <= c["jitter"] <= 10):
        raise ValueError("collision.jitter must be a whole number 0-10")
    if not (c["n_sigma"] > 0 and c["floor"] > 0):
        raise ValueError("collision.n_sigma and collision.floor must be > 0")
    if not (isinstance(c["confirm"], int) and c["confirm"] >= 1):
        raise ValueError("collision.confirm must be a whole number >= 1")
    if not 0 < c["max_load"] <= 100:
        raise ValueError("collision.max_load must be 0-100 %")
    if not (isinstance(c["passes"], int) and c["passes"] >= 2):
        raise ValueError("collision.passes must be at least 2")
    if not 1 <= c["speed"] <= 3400 or not 0 <= c["accel"] <= 254 or c["pause"] < 0:
        raise ValueError("collision.speed must be 1-3400, accel 0-254, pause >= 0")

    g = cfg["graph"]
    if not g["ids"] or any(i not in ARM_IDS | WHEEL_IDS for i in g["ids"]):
        raise ValueError("graph.ids must be servo IDs 1-9")
    if not (5 <= g["rate"] <= 60 and isinstance(g["smooth"], int) and 1 <= g["smooth"] <= 50):
        raise ValueError("graph.rate must be 5-60 and graph.smooth a whole number 1-50")
    if not (2 <= g["seconds"] <= 120 and g["scale"] > 0 and g["jump"] > 0):
        raise ValueError("graph.seconds must be 2-120, graph.scale and graph.jump > 0")
    if not (isinstance(g["port"], int) and 1024 <= g["port"] <= 65535):
        raise ValueError("graph.port must be 1024-65535")

    a = cfg["arm_model"]
    if not {"1", "2", "3", "4", "5"} <= set(a["ranges"]) <= {"1", "2", "3", "4", "5", "6"}:
        raise ValueError('arm_model.ranges needs joints "1" to "5" (and "6", the gripper)')
    for sid, r in a["ranges"].items():
        if not (len(r) == 2 and 0 <= r[0] < r[1] <= 4095):
            raise ValueError(f"arm_model.ranges[{sid}] must be [min, max] in 0-4095")
    for axis in ("x", "y", "z"):
        b = a["bounds"][axis]
        if not (len(b) == 2 and b[0] < b[1]):
            raise ValueError(f"arm_model.bounds.{axis} must be [low, high] with low < high")
    if not (0 <= a["margin"] <= 20 and 0.5 <= a["tip_speed"] <= 10
            and 5 <= a["joint_speed"] <= 90 and 10 <= a["rate"] <= 50):
        raise ValueError("arm_model: margin 0-20, tip_speed 0.5-10, joint_speed 5-90, rate 10-50")

    r = cfg["ros"]
    if not (10 <= r["rate"] <= 60 and 5 <= r["max_joint_speed"] <= 180
            and 0 <= r["stop_pause"] <= 10 and 0.2 <= r["diagnostics_rate"] <= 10):
        raise ValueError("ros: rate 10-60, max_joint_speed 5-180, stop_pause 0-10, "
                         "diagnostics_rate 0.2-10")
    return cfg


def load_config(path=CONFIG_PATH):
    user = {}
    if os.path.exists(path):
        with open(path) as f:
            user = json.load(f)
    return validate(_merge(DEFAULTS, user))


def save_config(cfg, path=CONFIG_PATH):
    validate(cfg)
    with open(path, "w") as f:
        json.dump(cfg, f, indent=2)
        f.write("\n")
