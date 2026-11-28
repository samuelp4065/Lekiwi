#!/usr/bin/env python3
"""
Measure how the wheels move the camera, and save it to config.json.

  1. Turn test:    turns about 8° one way, then back.
  2. Forward test: drives about 6 cm forward, then back the same way.
     It checks that "forward" really moves toward what the camera sees, and
     estimates which pan position looks along the robot's front (pan.forward).

Before running:
  - robot on the floor, about 1 m clear around it (especially in front)
  - camera looking at a scene with detail, nothing moving in view
  - stay near the power switch

    python calibration/calibrate_base.py              # measure and save
    python calibration/calibrate_base.py --dry-run    # measure only
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

if not __package__:   # started as a file (e.g. python tools/teleop.py): make the project importable
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from calibration.find_directions import fresh_frame
from config import load_config, save_config
from robot.arm import Joint
from robot.base import Base, exit_cleanly_on_signals
from robot.servo_bus import Bus
from vision.tracker import Camera


ADDR_VOLTAGE = 62   # 1 byte, 0.1 V units


def run_for(base, vx, wz, seconds):
    """Drive for `seconds` (ramped), then ramp down to a full stop.
    Returns the lowest supply voltage seen (V) - a big dip means a weak battery."""
    lowest = 99.0

    def sample():
        nonlocal lowest
        v = base.bus.read_byte(base.ids[0], ADDR_VOLTAGE)
        if v:
            lowest = min(lowest, v / 10)

    end = time.time() + seconds
    while time.time() < end:
        base.drive(vx, wz)
        sample()
        time.sleep(0.05)
    while base.vx or base.wz:
        base.drive(0, 0)
        sample()
        time.sleep(0.05)
    base.stop()
    time.sleep(0.6)                      # let the robot and the image settle
    return lowest


def matched_points(a, b, n_features=2000):
    """ORB feature matches between two frames: (points in a, points in b)."""
    orb = cv2.ORB_create(n_features)
    ga, gb = (cv2.cvtColor(f, cv2.COLOR_BGR2GRAY) for f in (a, b))
    ka, da = orb.detectAndCompute(ga, None)
    kb, db = orb.detectAndCompute(gb, None)
    if da is None or db is None:
        return np.empty((0, 2), np.float32), np.empty((0, 2), np.float32)
    matches = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(da, db)
    pa = np.float32([ka[m.queryIdx].pt for m in matches]).reshape(-1, 2)
    pb = np.float32([kb[m.trainIdx].pt for m in matches]).reshape(-1, 2)
    return pa, pb


def turn_shift(a, b):
    """Sideways image shift caused by turning: (median dx, agreeing points).
    Matches individual features, so a mostly plain view (carpet) still works."""
    pa, pb = matched_points(a, b)
    if len(pa) < 15:
        return None, len(pa)
    d = pb - pa
    dx = float(np.median(d[:, 0]))
    agree = int(np.sum(np.abs(d[:, 0] - dx) < 8))       # points moving together
    return (dx if agree >= 15 else None), agree


def expansion_center(a, b, rng=np.random.default_rng(0)):
    """Driving straight makes every point move directly away from one spot: the
    point the robot is heading toward (focus of expansion). Works with near and
    far objects mixed. Returns (foe_x, foe_y, inliers, outward_fraction) or None."""
    pa, pb = matched_points(a, b)
    v = pb - pa
    mag = np.linalg.norm(v, axis=1)
    keep = (mag > 1.0) & (mag < 120)
    pa, v, mag = pa[keep], v[keep], mag[keep]
    if len(pa) < 20:
        return None
    n = np.stack([-v[:, 1], v[:, 0]], axis=1) / mag[:, None]   # normal of each flow line
    c = np.sum(n * pa, axis=1)                                 # line: n . x = c
    best, best_in = None, None
    for _ in range(300):                                       # RANSAC over line pairs
        i, j = rng.choice(len(pa), 2, replace=False)
        A = np.stack([n[i], n[j]])
        if abs(np.linalg.det(A)) < 0.2:
            continue
        foe = np.linalg.solve(A, [c[i], c[j]])
        inl = np.abs(n @ foe - c) < 4.0                        # px from each flow line
        if best_in is None or inl.sum() > best_in.sum():
            best, best_in = foe, inl
    if best_in is None or best_in.sum() < 15:
        return None
    foe, *_ = np.linalg.lstsq(n[best_in], c[best_in], rcond=None)   # refine on inliers
    outward = float(np.mean(np.sum(v[best_in] * (pa[best_in] - foe), axis=1) > 0))
    return float(foe[0]), float(foe[1]), int(best_in.sum()), outward


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--turn", type=float, default=16.0, help="turn test speed, deg/s")
    ap.add_argument("--speed", type=float, default=0.06, help="forward test speed, m/s")
    ap.add_argument("--dry-run", action="store_true", help="don't write config.json")
    args = ap.parse_args()
    exit_cleanly_on_signals()

    cfg = load_config()
    ctrl = cfg["control"]
    try:
        bus = Bus()
    except OSError as e:
        sys.exit(f"Can't open the servo port: {e.strerror}. Is another servo program running?")

    joints, held, base = [], [], None
    try:
        with Camera(**cfg["camera"]) as cam:
            # Hold pan/tilt so the camera can't move relative to the base
            for name in ("pan", "tilt"):
                j = Joint(bus, name, cfg[name], ctrl["speed"], ctrl["accel"])
                held.append(j.torque_enabled())
                j.hold_here()
                joints.append(j)
            pan = joints[0]
            base = Base(bus, cfg["base"])
            base.enable()
            time.sleep(0.5)

            # ---- 1. turn test ----
            print(f"Turn test: turning at {args.turn:.0f} deg/s for 0.5 s, then back...")
            a = fresh_frame(cam)
            v1 = run_for(base, 0, +args.turn, 0.5)
            b = fresh_frame(cam)
            v2 = run_for(base, 0, -args.turn, 0.5)
            c = fresh_frame(cam)
            print(f"  lowest supply voltage while turning: {min(v1, v2):.1f} V")
            dx1, n1 = turn_shift(a, b)
            dx2, n2 = turn_shift(b, c)
            fmt = lambda dx, n: f"dx {dx:+6.1f} ({n} points)" if dx is not None else f"unclear ({n} points)"
            print(f"  turn +: image {fmt(dx1, n1)}")
            print(f"  turn -: image {fmt(dx2, n2)}")
            turn_sign = None
            if dx1 is None or dx2 is None or dx1 * dx2 > 0 or min(abs(dx1), abs(dx2)) < 5:
                print("  ✗ turn not measured (no clear, opposite shifts) - more detail in view?")
            else:
                turn_dx = (dx1 - dx2) / 2
                # Turn the base the way that shifts the image like +pan counts do,
                # so turning helps bring the arm back to the front.
                pan_dir = -pan.sign                       # +pan counts move the image this way
                turn_sign = pan_dir * (1 if turn_dx > 0 else -1)
                print(f"  ✓ positive turn moves the image {'right' if turn_dx > 0 else 'left'}"
                      f" → turn_sign {turn_sign:+d}")

            # ---- 2. forward test ----
            print(f"\nForward test: {args.speed:.2f} m/s for 1 s, then back...")
            d = fresh_frame(cam)
            v1 = run_for(base, +args.speed, 0, 1.0)
            e = fresh_frame(cam)
            v2 = run_for(base, -args.speed, 0, 1.0)
            print(f"  lowest supply voltage while driving: {min(v1, v2):.1f} V")
            fwd = expansion_center(d, e)
            new_forward = None
            if fwd is None:
                print("  ✗ forward motion not measured (not enough matching detail)")
            else:
                foe_x, foe_y, n, outward = fwd
                print(f"  expansion center x {foe_x:.0f}, y {foe_y:.0f} "
                      f"({n} points, {outward:.0%} moving outward)")
                if outward < 0.3:
                    print("  ✗ points moved INWARD: 'forward' drives away from what the camera sees."
                          " The camera faces the robot's back - fix before following!")
                elif outward < 0.7:
                    print("  ~ unclear direction - the camera may face sideways")
                else:
                    print("  ✓ driving forward moves toward what the camera sees")
                    off_px = foe_x - cam.width / 2
                    counts = pan.sign * off_px / pan.px_per_count
                    deg = counts * 360 / 4096
                    print(f"  the robot heads {abs(deg):.0f}° to the "
                          f"{'right' if off_px > 0 else 'left'} of the camera's center")
                    if abs(deg) <= 30 and n >= 25:
                        new_forward = int(round(pan.goal + counts))
                        print(f"  → pan.forward ≈ {new_forward} (was {cfg['pan']['forward']})")
                    else:
                        print("  (not reliable enough - pan.forward unchanged)")
    finally:
        if base:
            base.close()                       # zero speed + wheel power off
        for j, was_held in zip(joints, held):
            if not was_held:
                j.release()                    # leave the arm as we found it
        bus.close()

    changed = False
    if turn_sign is not None:
        cfg["base"]["turn_sign"] = turn_sign
        changed = True
    if new_forward is not None and cfg["pan"]["min"] <= new_forward <= cfg["pan"]["max"]:
        cfg["pan"]["forward"] = new_forward
        changed = True
    if not changed:
        sys.exit("\nNothing to save - config.json unchanged.")
    if args.dry_run:
        print("\n--dry-run: config.json not changed")
    else:
        save_config(cfg)
        print(f"\nSaved: base.turn_sign {cfg['base']['turn_sign']}, pan.forward {cfg['pan']['forward']}")


if __name__ == "__main__":
    main()
