#!/usr/bin/env python3
"""
Check the C++ collision detector: against the same maths written in Python, then in
full sweeps on a simulated arm. Never opens the servo port, so the robot can't move.

    python cpp/test_collision.py
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from robot.collision import (CollisionDetector, Sweep, baseline_from, free_air_check, hold_here,
                             move_to_start, run_sweep)
from robot.sim_bus import SimBus

JOINTS = [2, 3, 4]
INF = float("inf")


# ---- the same maths in Python ------------------------------------------------

def average(values):
    total = 0.0
    for v in values:        # not sum(): newer Pythons round it differently
        total += v
    return total / len(values)


def smooth_py(values, n):
    return [average(values[max(0, k - n + 1):k + 1]) for k in range(len(values))]


def baseline_py(passes, smooth, jitter):
    mean, spread = {}, {}
    for sid in JOINTS:
        curves = [smooth_py(p[sid], smooth) for p in passes]
        n = len(curves[0])
        mean[sid] = [average([c[k] for c in curves]) for k in range(n)]
        spread[sid] = []
        for k in range(n):
            near = [v for c in curves for v in c[max(0, k - jitter):k + jitter + 1]]
            mu = average(near)
            spread[sid].append(math.sqrt(average([(v - mu) * (v - mu) for v in near])))
    return mean, spread


def detect_py(loads, base, smooth, n_sigma, floor, confirm, max_load):
    """First hit as (k, joint, reason), or None."""
    curves = {sid: smooth_py(loads[sid], smooth) for sid in JOINTS}
    outside, over = dict.fromkeys(JOINTS, 0), dict.fromkeys(JOINTS, 0)
    for k in range(len(loads[JOINTS[0]])):
        hits = []
        for sid in JOINTS:
            if base:
                i = min(k, len(base[0][sid]) - 1)
                residual = abs(curves[sid][k] - base[0][sid][i])
                outside[sid] = outside[sid] + 1 if residual > floor + n_sigma * base[1][sid][i] else 0
            over[sid] = over[sid] + 1 if abs(loads[sid][k]) > max_load else 0
            if outside[sid] >= confirm:
                hits.append((k, sid, "collision"))
            elif over[sid] >= confirm:
                hits.append((k, sid, "load limit"))
        if hits:
            return hits[0]
    return None


# ---- checks ------------------------------------------------------------------

def random_pass(rng, n, bump=0.0):
    loads = {sid: [round(15 * math.sin(k / 9 + sid) + rng.gauss(0, 1.5), 1) for k in range(n)]
             for sid in JOINTS}
    if bump:
        sid, start = rng.choice(JOINTS), rng.randrange(n)
        for k in range(start, min(n, start + 12)):
            loads[sid][k] += bump
    return loads


def test_against_python():
    rng = random.Random(1)
    reasons = {"collision": 0, "load limit": 0, None: 0}
    for case in range(300):
        n, smooth, jitter = rng.randint(1, 120), rng.randint(1, 12), rng.randint(0, 4)
        settings = (smooth, rng.uniform(1, 5), rng.uniform(1, 6), rng.randint(1, 4), rng.uniform(20, 70))
        passes = [random_pass(rng, n) for _ in range(rng.randint(2, 4))]
        base = baseline_from(passes, JOINTS, smooth, jitter)
        assert base == baseline_py(passes, smooth, jitter), f"case {case}: baselines differ"
        if case % 5 == 0:
            base = None                                  # only the load limit
        loads = random_pass(rng, n + 5, bump=rng.choice([0, 10, -20, 60]))   # runs past the baseline
        det = CollisionDetector(*(base or (None, None)), *settings)
        got = None
        for repeat in range(2):                          # the second time checks reset()
            det.reset()
            for k in range(n + 5):
                _, hit = det.update(k, {sid: loads[sid][k] for sid in JOINTS})
                if hit:
                    break
            got = hit and (hit["k"], hit["joint"], hit["reason"])
            want = detect_py(loads, base, *settings)
            assert got == want, f"case {case}, run {repeat + 1}: expected {want}, got {got}"
        reasons[got and got[2]] += 1
    assert all(reasons.values()), reasons                # every outcome was really tried
    return ", ".join(f"{count} {reason or 'no hit'}" for reason, count in reasons.items())


def test_simulated_arm():
    random.seed(1)
    bus = SimBus()
    here = [bus.read_position(sid) for sid in JOINTS]
    middle = [2048 if abs(p - 2048) > 300 else p + 400 for p in here]
    middle = [p + max(-400, min(400, m - p)) for p, m in zip(here, middle)]
    sweep = Sweep(JOINTS, [here, middle, here], pause=0.3)
    rate = 27
    hold_here(bus, JOINTS)
    passes = []
    for _ in range(3):
        move_to_start(bus, sweep, rate, 60, 2)
        result = run_sweep(bus, sweep, rate, CollisionDetector.limit_only(60, 2))
        assert result["hit"] is None, result["hit"]
        passes.append(result["loads"])
    checks = free_air_check(passes, JOINTS, 8, 2, 4, 4)
    det = CollisionDetector(*baseline_from(passes, JOINTS, 8, 2), 8, 4, 4, 2, 60)

    move_to_start(bus, sweep, rate, 60, 2)
    result = run_sweep(bus, sweep, rate, det)
    assert result["hit"] is None, f"false alarm in free air: {result['hit']}"
    assert set(det.closest) == set(JOINTS)

    move_to_start(bus, sweep, rate, 60, 2)
    bus.walls[3] = (here[1] + middle[1]) // 2            # block the elbow halfway
    result = run_sweep(bus, sweep, rate, det)
    hit = result["hit"]
    assert hit and hit["joint"] == 3, f"the wall was missed: {hit}"
    return f"free air reached {max(c[0] for c in checks):.0%} of the tolerance; wall: {hit['message']}"


def main():
    failed = 0
    for name, test in (("300 random cases equal Python", test_against_python),
                       ("learn, run and stop at a wall (simulated)", test_simulated_arm)):
        try:
            print(f"ok    {name}: {test()}")
        except AssertionError as e:
            failed += 1
            print(f"FAIL  {name}: {e}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
