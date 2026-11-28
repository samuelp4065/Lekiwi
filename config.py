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
