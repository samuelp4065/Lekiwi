"""
Collision detection from servo load. This is not a dynamics model: it compares
each joint's load with the load the same motion took in free air.

The load is the STS3215's Present Load register (60): the drive duty the servo
applies, in % of full power, signed by direction. It rises when a joint has to
push harder than usual, for example against an obstacle.

  1. A Sweep is a list of arm poses run on a fixed timetable, so sample k of
     every run happens at the same point of the motion.
  2. Learn: run the sweep a few times in free air. For each joint and sample,
     the baseline is the mean smoothed load and the spread is how much it varied.
  3. Detect: run the same sweep. residual = smoothed load - baseline. If it stays
     outside floor + n_sigma x spread for `confirm` samples in a row on any
     joint, that's a collision, and the arm stops where it is.

Loads are smoothed with a moving average over the last `smooth` samples (8 at
27 Hz = 0.3 s), when learning and when detecting, so both have the same lag.

The maths of steps 2 and 3 is C++ (cpp/collision.cpp, loaded by collision_cpp.py).
This file holds the sweeps, the files, and everything that talks to the servos.

    sweep = Sweep.load("sweeps/wave.json")
    passes = [run_sweep(bus, sweep, 27, CollisionDetector.limit_only(60, 2))["loads"]
              for _ in range(3)]                          # free air, back to start in between
    mean, spread = baseline_from(passes, sweep.joints, smooth=8, jitter=2)
    detector = CollisionDetector(mean, spread, smooth=8, n_sigma=4, floor=4,
                                 confirm=2, max_load=60)
    result = run_sweep(bus, sweep, 27, detector)          # result["hit"]: None or what happened
"""
import hashlib
import json
import math
import time
from ctypes import byref

from config import ARM_IDS, JOINT_NAMES, WHEEL_IDS
from robot.collision_cpp import Row, doubles, library
from robot.servo_bus import ADDR_OPERATING_MODE, POS_MAX, POS_MIN, SPEED_MAX

POSITION_MODE = 0
STOP_ACCEL = 100        # x100 steps/s^2: stops a 400 steps/s joint in 40 ms
COLLISION = 1           # enum Hit in cpp/collision.hpp (2 = load limit)
MAX_MISSED_READS = 3    # a joint not answering this many samples in a row stops the sweep


def joint_name(sid):
    return f"{JOINT_NAMES.get(sid, 'joint')} (ID {sid})"


def load_percent(raw):
    """Present Load register value (0.1 % steps) → % of full drive power."""
    return raw / 10.0


class CollisionStop(RuntimeError):
    """The arm was stopped: collision, load over the limit, or a servo not answering."""

    def __init__(self, hit):
        super().__init__(hit["message"])
        self.hit = hit


# ---- sweeps ---------------------------------------------------------------

def motion_time(distance, speed, accel):
    """Seconds for a servo to move `distance` steps with a trapezoid speed profile.
    accel in x100 steps/s^2 (0 = the servo's maximum, no ramp)."""
    if distance <= 0:
        return 0.0
    if accel <= 0:
        return distance / speed
    a = accel * 100.0
    if distance >= speed * speed / a:               # reaches full speed
        return distance / speed + speed / a
    return 2.0 * math.sqrt(distance / a)            # too short: accelerate, then brake


class Sweep:
    """Arm poses visited in order. All joints of a move start together and are
    slowed so they arrive together; each pose is then held for `pause` seconds."""

    def __init__(self, joints, waypoints, speed=400, accel=20, pause=0.5, name="sweep"):
        joints = [int(j) for j in joints]
        if not joints or len(set(joints)) != len(joints):
            raise ValueError("a sweep needs one or more different joints")
        for sid in joints:
            if sid in WHEEL_IDS or sid not in ARM_IDS:
                raise ValueError(f"ID {sid} is not an arm joint - refusing to sweep it")
        if len(waypoints) < 2:
            raise ValueError("a sweep needs at least 2 poses")
        for w in waypoints:
            if len(w) != len(joints) or not all(POS_MIN <= int(p) <= POS_MAX for p in w):
                raise ValueError(f"bad pose {w}: need {len(joints)} positions in 0-4095")
        if not (1 <= speed <= SPEED_MAX and 0 <= accel <= 254 and pause >= 0):
            raise ValueError("sweep speed must be 1-3400, accel 0-254, pause >= 0")
        self.joints = joints
        self.waypoints = [[int(p) for p in w] for w in waypoints]
        self.speed, self.accel, self.pause = int(speed), int(accel), float(pause)
        self.name = name

    def to_dict(self):
        return {"joints": self.joints, "speed": self.speed, "accel": self.accel,
                "pause": self.pause, "waypoints": self.waypoints}

    @property
    def fingerprint(self):
        """Changes whenever the motion changes, so an old baseline isn't used by mistake."""
        text = json.dumps(self.to_dict(), sort_keys=True)
        return hashlib.sha1(text.encode()).hexdigest()[:12]

    def save(self, path):
        with open(path, "w") as f:
            json.dump(self.to_dict(), f, indent=2)
            f.write("\n")

    @classmethod
    def load(cls, path, name=None):
        with open(path) as f:
            d = json.load(f)
        return cls(d["joints"], d["waypoints"], d.get("speed", 400), d.get("accel", 20),
                   d.get("pause", 0.5), name=name or path)

    def schedule(self, rate):
        """The timetable at `rate` samples/s: (commands, n). commands[k] = {sid: (goal, speed)}
        is sent at sample k; n = samples in all. It starts with `pause` s at pose 0."""
        k = round(self.pause * rate)
        commands = {}
        for a, b in zip(self.waypoints, self.waypoints[1:]):
            deltas = [abs(q - p) for p, q in zip(a, b)]
            far = max(deltas)
            if far:
                commands[k] = {sid: (goal, max(1, round(self.speed * d / far)))
                               for sid, goal, d in zip(self.joints, b, deltas) if d}
            # 20 % extra time, because the servo's real profile isn't exactly a trapezoid
            k += math.ceil((1.2 * motion_time(far, self.speed, self.accel) + self.pause) * rate)
        return commands, k


# ---- baseline -------------------------------------------------------------

def baseline_from(passes, joints, smooth, jitter):
    """Free-air baseline from passes = [{sid: [load % per sample]}, ...].
    Returns (mean, spread), each {sid: [value per sample]}. The spread is the
    standard deviation over all passes *and* the samples within `jitter` of k,
    so a steep part of the curve tolerates a little timing difference."""
    if len(passes) < 2:
        raise ValueError("need at least 2 free-air passes")
    n = min(len(p[sid]) for p in passes for sid in joints)
    if n < 1 or smooth < 1 or jitter < 0:
        raise ValueError("a baseline needs samples, smooth >= 1 and jitter >= 0")
    mean, spread = {}, {}
    for sid in joints:
        loads = doubles([v for p in passes for v in p[sid][:n]])
        m, s = doubles([0.0] * n), doubles([0.0] * n)
        library().collision_learn(loads, len(passes), n, smooth, jitter, m, s)
        mean[sid], spread[sid] = list(m), list(s)
    return mean, spread


def save_baseline(path, sweep, rate, passes):
    """Keep the raw free-air passes; the baseline is computed from them when loaded,
    so `smooth` and `jitter` can be changed later without running the arm again."""
    data = {"sweep": sweep.fingerprint, "rate": rate, "joints": sweep.joints,
            "learned": time.strftime("%Y-%m-%d %H:%M:%S"),
            "passes": [{str(sid): [round(v, 1) for v in p[sid]] for sid in sweep.joints}
                       for p in passes]}
    with open(path, "w") as f:
        json.dump(data, f)
        f.write("\n")


def load_baseline(path, sweep, rate):
    """The free-air passes saved by save_baseline, checked against the sweep and rate."""
    with open(path) as f:
        data = json.load(f)
    if data["sweep"] != sweep.fingerprint or data["joints"] != sweep.joints:
        raise ValueError("the sweep changed since its baseline was learned - run 'learn' again")
    if abs(data["rate"] - rate) > 1e-6:
        raise ValueError(f"baseline was learned at {data['rate']} samples/s, collision.rate is "
                         f"{rate} - set it back or run 'learn' again")
    return [{int(sid): v for sid, v in p.items()} for p in data["passes"]], data


# ---- detection ------------------------------------------------------------

class CollisionDetector:
    """Feed it one sample at a time with update(k, loads)."""

    _handle = None

    def __init__(self, mean, spread, smooth, n_sigma, floor, confirm, max_load):
        """mean, spread: from baseline_from, or None for only the max_load check."""
        if smooth < 1 or confirm < 1:
            raise ValueError("smooth and confirm must be at least 1")
        self.max_load = max_load
        self.joints = None if mean is None else set(mean)
        self._lib = library()
        self._handle = self._lib.collision_new(smooth, n_sigma, floor, confirm, max_load)
        for sid in self.joints or ():
            if not mean[sid] or len(mean[sid]) != len(spread[sid]):
                raise ValueError(f"bad baseline for {joint_name(sid)}")
            self._lib.collision_set_baseline(self._handle, sid, doubles(mean[sid]),
                                             doubles(spread[sid]), len(mean[sid]))

    def __del__(self):
        if self._handle:
            self._lib.collision_free(self._handle)

    @classmethod
    def limit_only(cls, max_load, confirm):
        """No baseline yet (learning, moving to the start): only the hard load limit."""
        return cls(None, None, 1, 1.0, 1.0, confirm, max_load)

    def reset(self):
        self._lib.collision_reset(self._handle)

    @property
    def closest(self):
        """{sid: largest |residual| / tolerance since the last reset}"""
        ratios = {sid: self._lib.collision_closest(self._handle, sid) for sid in self.joints or ()}
        return {sid: r for sid, r in ratios.items() if r >= 0}

    def update(self, k, loads):
        """loads: {sid: load %}. Returns (rows, hit).
        rows[sid] = (load, smoothed, baseline, tolerance, residual); the last three are
        None without a baseline. hit = None, or a dict saying what happened."""
        rows, hit = {}, None
        for sid, load in loads.items():
            if self.joints is not None and sid not in self.joints:
                raise KeyError(f"no baseline for {joint_name(sid)}")
            row = Row()
            found = self._lib.collision_update(self._handle, sid, k, load, byref(row))
            smoothed, base, tol, resid = row.smoothed, row.baseline, row.tolerance, row.residual
            if self.joints is None:
                base = tol = resid = None
            rows[sid] = (load, smoothed, base, tol, resid)
            if hit or not found:
                continue
            if found == COLLISION:
                reason = "collision"
                message = (f"collision at {joint_name(sid)}: load {smoothed:+.1f} %, "
                           f"free air {base:+.1f} % (residual {resid:+.1f}, tolerance ±{tol:.1f})")
            else:
                reason = "load limit"
                message = f"{joint_name(sid)} load {load:+.1f} % is over the {self.max_load:.0f} % limit"
            hit = {"joint": sid, "k": k, "reason": reason, "load": load,
                   "residual": resid, "tolerance": tol, "message": message}
        return rows, hit


def free_air_check(passes, joints, smooth, jitter, n_sigma, floor):
    """How close each free-air pass comes to a false alarm, judged against a baseline
    learned from the *other* passes. Returns [(ratio, sid, k), ...] per pass, where
    ratio = largest |residual| / tolerance (1.0 or more would have been a collision).
    Needs 3 or more passes."""
    results = []
    for i, held_out in enumerate(passes):
        mean, spread = baseline_from(passes[:i] + passes[i + 1:], joints, smooth, jitter)
        det = CollisionDetector(mean, spread, smooth, n_sigma, floor, 1, float("inf"))
        worst = (0.0, joints[0], 0)
        for k in range(len(mean[joints[0]])):
            rows, _ = det.update(k, {sid: held_out[sid][k] for sid in joints})
            for sid, (_, _, _, tol, resid) in rows.items():
                if abs(resid) / tol > worst[0]:
                    worst = (abs(resid) / tol, sid, k)
        results.append(worst)
    return results


# ---- running on the arm ---------------------------------------------------

def check_joints(bus, joints):
    """Each joint answers and is in position mode. Returns {sid: position}."""
    positions = {}
    for sid in joints:
        if sid in WHEEL_IDS or sid not in ARM_IDS:
            raise ValueError(f"ID {sid} is not an arm joint - refusing to control it")
        mode = bus.read_byte(sid, ADDR_OPERATING_MODE)
        if mode is None:
            raise RuntimeError(f"{joint_name(sid)} does not answer - check power and wiring")
        if mode != POSITION_MODE:
            raise RuntimeError(f"{joint_name(sid)} is in mode {mode}, not position mode - refusing")
        positions[sid] = bus.read_position(sid)
        if positions[sid] is None:
            raise RuntimeError(f"{joint_name(sid)}: could not read its position")
    return positions


def hold_here(bus, joints):
    """Hold the joints where they are: goal = present position first, *then* holding
    power on, so nothing jumps to an old goal."""
    for sid, pos in check_joints(bus, joints).items():
        bus.set_position(sid, pos, 400, STOP_ACCEL)
        bus.set_torque(sid, True)


def freeze(bus, joints):
    """Stop the joints where they are now (goal = present position)."""
    for sid in joints:
        pos = bus.read_position(sid)
        if pos is not None:
            bus.set_position(sid, pos, SPEED_MAX, STOP_ACCEL)


def run_sweep(bus, sweep, rate, detector, on_sample=None):
    """Run the sweep once. The arm must already hold pose 0 (see move_to_start).
    Each sample: send the timetable's goals, read every joint, update the detector.
    On a hit, Ctrl+C or a servo not answering, the joints stop where they are.

    on_sample(k, t, states, rows, hit) is called every sample (printing, logging);
    states = {sid: (pos, speed, load %)}.
    Returns {"loads": {sid: [%...]}, "hit": None or dict, "late": samples > 1 period late}.
    """
    commands, n = sweep.schedule(rate)
    loads = {sid: [] for sid in sweep.joints}
    last = {sid: (None, 0, 0.0) for sid in sweep.joints}
    missed = {sid: 0 for sid in sweep.joints}
    detector.reset()
    late, hit = 0, None
    t0 = time.monotonic()
    try:
        for k in range(n):
            for sid, (goal, speed) in commands.get(k, {}).items():
                bus.set_position(sid, goal, speed, sweep.accel)
            states = {}
            for sid in sweep.joints:
                s = bus.read_state(sid)
                if s is None:
                    missed[sid] += 1
                    if missed[sid] >= MAX_MISSED_READS:
                        hit = {"joint": sid, "k": k, "reason": "no reply", "load": None,
                               "residual": None, "tolerance": None,
                               "message": f"{joint_name(sid)} stopped answering"}
                    states[sid] = last[sid]                 # reuse the last good reading
                else:
                    missed[sid] = 0
                    states[sid] = last[sid] = (s[0], s[1], load_percent(s[2]))
                loads[sid].append(states[sid][2])
            rows, found = detector.update(k, {sid: st[2] for sid, st in states.items()})
            hit = hit or found
            if hit:
                freeze(bus, sweep.joints)
            if on_sample:
                on_sample(k, time.monotonic() - t0, states, rows, hit)
            if hit:
                break
            wait = t0 + (k + 1) / rate - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            elif wait < -1.0 / rate:
                late += 1
    except BaseException:                                   # Ctrl+C, USB error, ...
        freeze(bus, sweep.joints)
        raise
    return {"loads": loads, "hit": hit, "late": late}


def move_to_start(bus, sweep, rate, max_load, confirm, speed=300):
    """Move slowly from wherever the arm is to pose 0 of the sweep, then let it settle.
    Only the hard load limit is checked (there's no baseline for this move).
    Raises CollisionStop if it trips."""
    here = check_joints(bus, sweep.joints)
    start = [[here[sid] for sid in sweep.joints], sweep.waypoints[0]]
    move = Sweep(sweep.joints, start, speed=min(speed, sweep.speed), accel=sweep.accel,
                 pause=0.4, name="move to start")
    result = run_sweep(bus, move, rate, CollisionDetector.limit_only(max_load, confirm))
    if result["hit"]:
        raise CollisionStop(result["hit"])
    for sid, goal in zip(sweep.joints, sweep.waypoints[0]):
        pos = bus.read_position(sid)
        if pos is None or abs(pos - goal) > 25:
            freeze(bus, sweep.joints)
            raise RuntimeError(f"{joint_name(sid)} didn't reach the start pose "
                               f"(at {pos}, wanted {goal}) - is something in the way?")
