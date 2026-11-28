#!/usr/bin/env python3
"""
Measure which way the pan and tilt joints move the camera image, and save it
to config.json ("sign" and "px_per_count" for each joint).

Each joint moves a small step (default 60 counts ≈ 5°) slowly, then back.
The image shift is measured with phase correlation, so no manual work.

Before running:
  - point the camera at a scene with detail (not a blank wall)
  - keep people and objects out of the camera view and away from the arm

    python calibration/find_directions.py              # measure and save
    python calibration/find_directions.py --dry-run    # measure only
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np

if not __package__:   # started as a file (e.g. python tools/teleop.py): make the project importable
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config import load_config, save_config
from robot.arm import Joint
from robot.servo_bus import Bus
from vision.tracker import Camera


def fresh_frame(cam, n=4):
    frame = None
    for _ in range(n):              # skip frames captured while still moving
        f = cam.read(timeout=2.0)
        if f is not None:
            frame = f
    if frame is None:
        raise RuntimeError("camera stopped sending frames")
    return frame


def image_shift(a, b):
    """How far the content of b moved compared to a: (dx, dy) pixels, confidence 0..1.
    dx > 0: content moved right.  dy > 0: content moved down."""
    ga = cv2.cvtColor(a, cv2.COLOR_BGR2GRAY).astype(np.float32)
    gb = cv2.cvtColor(b, cv2.COLOR_BGR2GRAY).astype(np.float32)
    win = cv2.createHanningWindow(ga.shape[::-1], cv2.CV_32F)
    (dx, dy), response = cv2.phaseCorrelate(ga, gb, win)
    return dx, dy, response


def measure(joint, cam, step, speed):
    was_holding = joint.torque_enabled()
    start = joint.hold_here()
    time.sleep(0.6)
    target = start + step if start + step <= joint.max else start - step
    if not joint.min <= target <= joint.max:
        raise RuntimeError(f"{joint}: no room for a {step}-count test move inside its limits")

    def settled_position():
        time.sleep(0.5)
        pos = joint.position()
        if pos is None:
            raise RuntimeError(f"{joint}: could not read its position")
        return pos

    a, pos_a = fresh_frame(cam), settled_position()
    joint.move_to(target, speed=speed)
    joint.wait_until_near(target, tol=3)
    pos_b = settled_position()
    b = fresh_frame(cam)
    joint.move_to(start, speed=speed)
    joint.wait_until_near(start, tol=3)
    pos_c = settled_position()
    c = fresh_frame(cam)
    if not was_holding:
        joint.release()             # leave it as we found it

    # positions measured after settling, so the counts match the frames
    return (pos_b - pos_a, image_shift(a, b)), (pos_c - pos_b, image_shift(b, c))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--step", type=int, default=60, help="test move in counts (default 60 ≈ 5°)")
    ap.add_argument("--speed", type=int, default=200, help="test move speed, steps/s")
    ap.add_argument("--dry-run", action="store_true", help="don't write config.json")
    args = ap.parse_args()

    cfg = load_config()
    ctrl = cfg["control"]
    try:
        bus = Bus()
    except OSError as e:
        sys.exit(f"Can't open the servo port: {e.strerror}. Is tools/teleop.py or arm_follow.py running?")

    results = {}
    try:
        with Camera(**cfg["camera"]) as cam:
            for axis, main_i in (("pan", 0), ("tilt", 1)):
                joint = Joint(bus, axis, cfg[axis], ctrl["speed"], ctrl["accel"])
                print(f"\n{joint}: moving {args.step} counts and back...")
                (m1, (dx1, dy1, r1)), (m2, (dx2, dy2, r2)) = measure(
                    joint, cam, args.step, args.speed)
                print(f"  out : joint {m1:+4d} counts → image dx {dx1:+6.1f}  dy {dy1:+6.1f}"
                      f"  (confidence {r1:.2f})")
                print(f"  back: joint {m2:+4d} counts → image dx {dx2:+6.1f}  dy {dy2:+6.1f}"
                      f"  (confidence {r2:.2f})")

                moved = (m1 - m2) / 2                                         # average of both
                main_shift = ((dx1, dy1)[main_i] - (dx2, dy2)[main_i]) / 2
                other = ((dx1, dy1)[1 - main_i] - (dx2, dy2)[1 - main_i]) / 2
                problems = []
                if abs(m1) < args.step / 2 or abs(m2) < args.step / 2:
                    problems.append("the joint barely moved")
                if min(r1, r2) < 0.05:
                    problems.append("low confidence - point the camera at a scene with more detail")
                if abs(main_shift) < 2:
                    problems.append("the image hardly moved - is the camera mounted on the arm?")
                elif abs(other) > abs(main_shift):
                    problems.append("the image moved mostly along the other axis - "
                                    "the camera may be rotated (see 'rotate' in config.json)")
                if problems:
                    print("  ✗ " + "; ".join(problems))
                    continue

                per_count = main_shift / moved
                # A positive move shifting the content left (or up) means positive moves
                # bring an object on the right (or bottom) back toward the center.
                sign = -1 if per_count > 0 else 1
                results[axis] = (sign, round(abs(per_count), 3))
                word = ("right" if per_count > 0 else "left") if axis == "pan" else \
                       ("down" if per_count > 0 else "up")
                print(f"  ✓ +counts move the image {word}: {abs(per_count):.2f} px per count "
                      f"→ sign {sign:+d}")
    finally:
        bus.close()

    if not results:
        sys.exit("\nNothing measured - config.json unchanged.")
    for axis, (sign, ppc) in results.items():
        cfg[axis]["sign"], cfg[axis]["px_per_count"] = sign, ppc
    if args.dry_run:
        print("\n--dry-run: config.json not changed")
    else:
        save_config(cfg)
        print(f"\nSaved to config.json: " +
              ", ".join(f"{a} sign {s:+d} ({p} px/count)" for a, (s, p) in results.items()))


if __name__ == "__main__":
    main()
