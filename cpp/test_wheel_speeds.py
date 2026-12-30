#!/usr/bin/env python3
"""
Compile the C++ wheel_speeds() and compare it with the Python one in robot/base.py.
Only does maths: never opens the servo port, so the robot can't move.

    python cpp/test_wheel_speeds.py
"""
import os
import random
import subprocess
import sys
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from robot.base import Base

PROGRAM = os.path.join(HERE, "build", "wheel_speeds")
ROBOT = {"wheel_radius": 0.05, "base_radius": 0.125, "max_raw": 1500}
OTHER = {"wheel_radius": 0.04, "base_radius": 0.2, "max_raw": 900}   # catches hard-coded numbers


def python_speeds(vx, wz, cfg):
    base = SimpleNamespace(cfg=cfg, angles=[a * 3.141592653589793 / 180 for a in (150, -90, 30)])
    return Base.wheel_speeds(base, vx, wz)


def compile_cpp():
    os.makedirs(os.path.dirname(PROGRAM), exist_ok=True)
    sources = [os.path.join(HERE, f) for f in ("main.cpp", "wheel_speeds.cpp")]
    result = subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-O2", *sources, "-o", PROGRAM])
    if result.returncode:
        sys.exit("\nIt didn't compile. Fix the first error above, then run this again.")


def cpp_speeds(cases):
    text = "".join(f"{vx!r} {wz!r} {c['wheel_radius']} {c['base_radius']} {c['max_raw']}\n"
                   for vx, wz, c in cases)
    result = subprocess.run([PROGRAM], input=text, capture_output=True, text=True, timeout=10)
    lines = result.stdout.splitlines()
    if result.returncode or len(lines) != len(cases):
        sys.exit(f"The C++ program stopped early (exit code {result.returncode}). {result.stderr}")
    return [[int(v) for v in line.split()] for line in lines]


def main():
    rng = random.Random(1)
    groups = [
        ("forward and back", [(0.05, 0.0, ROBOT), (0.1, 0.0, ROBOT), (-0.1, 0.0, ROBOT)]),
        ("turning on the spot", [(0.0, 10.0, ROBOT), (0.0, -20.0, ROBOT)]),
        ("forward and turning", [(0.1, 20.0, ROBOT), (0.05, -15.0, ROBOT)]),
        ("too fast: scaled down", [(0.5, 0.0, ROBOT), (0.0, -200.0, ROBOT), (1.0, 90.0, ROBOT)]),
        ("standing still", [(0.0, 0.0, ROBOT)]),
        ("different robot size", [(0.1, 20.0, OTHER), (0.6, -40.0, OTHER)]),
        ("1000 random motions", [(rng.uniform(-0.6, 0.6), rng.uniform(-200, 200), ROBOT)
                                 for _ in range(1000)]),
    ]
    compile_cpp()
    failed = 0
    for name, cases in groups:
        wrong = [(case, want, got) for case, got in zip(cases, cpp_speeds(cases))
                 if (want := python_speeds(*case)) != got]
        print(f"{'FAIL' if wrong else 'ok  '}  {name}")
        if wrong:
            failed += 1
            (vx, wz, _), want, got = wrong[0]
            print(f"        vx={vx:.3f} m/s, wz={wz:.1f} deg/s: expected {want}, got {got}")
    print("\nAll passed: C++ and Python agree." if not failed else f"\n{failed} of {len(groups)} groups failed.")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
