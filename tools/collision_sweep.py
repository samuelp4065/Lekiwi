#!/usr/bin/env python3
"""
Collision detector for the arm, using servo load (no dynamics model).

Teach the arm a sweep (a few poses), let it learn how hard each joint works on
that sweep in free air, then run it with detection: if a joint has to push
harder (or less hard) than in free air, the arm stops where it is.

    python tools/collision_sweep.py record wave    # move the arm by hand, Enter at each pose
    python tools/collision_sweep.py learn wave     # run it 3 times in free air → baseline
    python tools/collision_sweep.py run wave       # run it with detection (--repeat N)
    python tools/collision_sweep.py watch          # no motion: live load of each joint
    python tools/collision_sweep.py watch --hold   # same, with the joints holding their pose
    python tools/collision_sweep.py run wave --graph   # with a live current graph of every motor

Watched joints: collision.joints in config.json (default: shoulder lift 2,
elbow flex 3, wrist flex 4). Thresholds are in the same section.

Files: sweeps/<name>.json (the poses), sweeps/<name>.baseline.json (free-air
loads) and sweeps/logs/<name>-<date>.csv (every sample of each run: position,
load, smoothed load, baseline, tolerance, residual).

Keep people and things out of the arm's reach while it moves. To test the
detector, hold a soft obstacle (a cushion, a foam block) in the arm's path
during 'run'.
"""
import argparse
import csv
import os
import sys
import time

if not __package__:   # started as a file (e.g. python tools/teleop.py): make the project importable
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config import load_config
from robot.collision import (CollisionDetector, CollisionStop, Sweep,
                             baseline_from, check_joints, free_air_check, hold_here,
                             joint_name, load_baseline, load_percent, move_to_start,
                             run_sweep, save_baseline)
from robot.collision_cpp import library
from robot.current_graph import graph_from_config, share_currents
from robot.servo_bus import Bus

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SWEEPS_DIR = os.path.join(ROOT, "sweeps")
LOGS_DIR = os.path.join(SWEEPS_DIR, "logs")
SHORT = {1: "pan", 2: "shoulder", 3: "elbow", 4: "wrist", 5: "roll", 6: "gripper"}
PRINT_EVERY = 0.33      # s between progress lines


def sweep_paths(name):
    if not name or not all(c.isalnum() or c in "-_" for c in name):
        raise ValueError("sweep names use letters, digits, - or _")
    return (os.path.join(SWEEPS_DIR, f"{name}.json"),
            os.path.join(SWEEPS_DIR, f"{name}.baseline.json"))


def open_sweep(name):
    path, base_path = sweep_paths(name)
    if not os.path.exists(path):
        raise ValueError(f"no sweep '{name}' - teach one first: python tools/collision_sweep.py record {name}")
    return Sweep.load(path, name=name), base_path


class Progress:
    """Prints a line about 3 times per second (and always on a hit)."""

    def __init__(self, rate, with_baseline):
        self.every = max(1, round(PRINT_EVERY * rate))
        self.with_baseline = with_baseline

    def __call__(self, k, t, states, rows, hit):
        if k % self.every and not hit:
            return
        parts = []
        for sid, (load, smoothed, base, tol, resid) in rows.items():
            if self.with_baseline:
                parts.append(f"{SHORT[sid]} {resid:+5.1f} (±{tol:4.1f})")
            else:
                parts.append(f"{SHORT[sid]} {smoothed:+5.1f} %")
        print(f"  {t:5.1f} s   " + "   ".join(parts), flush=True)


def report_free_air(passes, sweep, c):
    rate = c["rate"]
    mean, spread = baseline_from(passes, sweep.joints, c["smooth"], c["jitter"])
    print("\nFree-air load (smoothed):")
    for sid in sweep.joints:
        tols = sorted(c["floor"] + c["n_sigma"] * s for s in spread[sid])
        print(f"  {joint_name(sid):24s} {min(mean[sid]):+6.1f} .. {max(mean[sid]):+6.1f} %   "
              f"tolerance ±{tols[len(tols) // 2]:.1f} % typical, ±{tols[-1]:.1f} % widest")
    if len(passes) < 3:
        print("(learn with 3 or more passes to check for false alarms)")
        return
    print("\nFalse-alarm check (each pass against a baseline from the other passes):")
    checks = free_air_check(passes, sweep.joints, c["smooth"], c["jitter"], c["n_sigma"], c["floor"])
    for i, (ratio, sid, k) in enumerate(checks):
        print(f"  pass {i + 1}: closest {ratio:4.0%} of the tolerance "
              f"({joint_name(sid)}, at {k / rate:.1f} s)")
    worst = max(r for r, _, _ in checks)
    if worst >= 1:
        print("WARNING: a free-air pass crossed the tolerance, so this sweep would give false "
              "alarms. Raise collision.floor or collision.n_sigma, or learn with more passes.")
    elif worst > 0.7:
        print("Close to the tolerance: occasional false alarms are possible "
              "(raise collision.floor a little if they happen).")
    else:
        print("OK: free-air runs stay well inside the tolerance.")


# ---- commands ---------------------------------------------------------------

def cmd_record(args, cfg, bus):
    c = cfg["collision"]
    joints = c["joints"]
    path, _ = sweep_paths(args.name)
    if os.path.exists(path) and not args.force:
        raise ValueError(f"sweep '{args.name}' exists - pick another name or add --force")
    check_joints(bus, joints)
    print("Teaching a sweep for: " + ", ".join(joint_name(s) for s in joints))
    print("These joints go limp so you can move the arm by hand.")
    input("HOLD THE ARM, then press Enter... ")
    for sid in joints:
        bus.set_torque(sid, False)
    poses = []
    print("Move the arm to each pose and press Enter to save it. The first pose is the start;")
    print("save it again at the end for a there-and-back sweep.   u + Enter: undo   q + Enter: finish")
    try:
        while True:
            line = input(f"pose {len(poses)}> ").strip().lower()
            if line == "q":
                break
            if line == "u":
                if poses:
                    print(f"  removed pose {len(poses) - 1}: {poses.pop()}")
                continue
            here = check_joints(bus, joints)
            poses.append([here[sid] for sid in joints])
            print("  saved: " + "  ".join(f"{SHORT[sid]} {here[sid]}" for sid in joints))
    except (KeyboardInterrupt, EOFError):
        poses = []
        print("\ncancelled")
    finally:
        hold_here(bus, joints)
        print("The arm holds its pose now (tools/teleop.py 't' releases it).")
    if len(poses) < 2:
        raise ValueError("need at least 2 poses - nothing saved")
    sweep = Sweep(joints, poses, c["speed"], c["accel"], c["pause"], name=args.name)
    os.makedirs(SWEEPS_DIR, exist_ok=True)
    sweep.save(path)
    _, n = sweep.schedule(c["rate"])
    print(f"Saved {path}: {len(poses)} poses, {n / c['rate']:.1f} s per run at "
          f"{sweep.speed} steps/s. Next: python tools/collision_sweep.py learn {args.name}")


def cmd_learn(args, cfg, bus):
    c = cfg["collision"]
    rate = c["rate"]
    sweep, base_path = open_sweep(args.name)
    n_passes = args.passes or c["passes"]
    _, n = sweep.schedule(rate)
    print(f"Learning '{args.name}' in free air: {n_passes} runs of {n / rate:.1f} s. "
          "Keep the arm's path clear.")
    hold_here(bus, sweep.joints)
    passes = []
    for p in range(n_passes):
        move_to_start(bus, sweep, rate, c["max_load"], c["confirm"])
        print(f"pass {p + 1}/{n_passes}")
        result = run_sweep(bus, sweep, rate,
                           CollisionDetector.limit_only(c["max_load"], c["confirm"]),
                           on_sample=Progress(rate, with_baseline=False))
        if result["hit"]:
            raise CollisionStop(result["hit"])
        if result["late"]:
            print(f"  note: {result['late']} samples were late (the computer was busy)")
        passes.append(result["loads"])
    save_baseline(base_path, sweep, rate, passes)
    print(f"Saved {base_path}")
    report_free_air(passes, sweep, c)
    print(f"Next: python tools/collision_sweep.py run {args.name}")


def cmd_run(args, cfg, bus):
    c = cfg["collision"]
    rate = c["rate"]
    sweep, base_path = open_sweep(args.name)
    if not os.path.exists(base_path):
        raise ValueError(f"'{args.name}' has no baseline yet - run: "
                         f"python tools/collision_sweep.py learn {args.name}")
    passes, info = load_baseline(base_path, sweep, rate)
    mean, spread = baseline_from(passes, sweep.joints, c["smooth"], c["jitter"])
    detector = CollisionDetector(mean, spread, c["smooth"], c["n_sigma"], c["floor"],
                                 c["confirm"], c["max_load"])
    os.makedirs(LOGS_DIR, exist_ok=True)
    log_path = os.path.join(LOGS_DIR, f"{args.name}-{time.strftime('%Y%m%d-%H%M%S')}.csv")
    print(f"Running '{args.name}' with collision detection (baseline from {len(passes)} "
          f"free-air passes, {info['learned']}). Columns: residual (±tolerance), % of full power.")
    hold_here(bus, sweep.joints)
    progress = Progress(rate, with_baseline=True)
    with open(log_path, "w", newline="") as f:
        log = csv.writer(f)
        log.writerow(["run", "t", "k"] + [f"{col}_{sid}" for sid in sweep.joints for col in
                                          ("pos", "load", "smoothed", "baseline", "tolerance",
                                           "residual")] + ["hit"])

        for run in range(1, args.repeat + 1):
            def on_sample(k, t, states, rows, hit):
                cells = []
                for sid in sweep.joints:
                    load, smoothed, base, tol, resid = rows[sid]
                    cells += [states[sid][0], f"{load:.1f}", f"{smoothed:.2f}", f"{base:.2f}",
                              f"{tol:.2f}", f"{resid:.2f}"]
                log.writerow([run, f"{t:.3f}", k] + cells + [hit["reason"] if hit else ""])
                progress(k, t, states, rows, hit)

            move_to_start(bus, sweep, rate, c["max_load"], c["confirm"])
            print(f"run {run}/{args.repeat}")
            result = run_sweep(bus, sweep, rate, detector, on_sample=on_sample)
            f.flush()
            if result["late"]:
                print(f"  note: {result['late']} samples were late (the computer was busy)")
            if result["hit"]:
                hit = result["hit"]
                print(f"\n*** STOPPED at {hit['k'] / rate:.2f} s: {hit['message']}")
                print(f"Log: {log_path}")
                return 1
            print("  no collision; closest: " + ", ".join(
                f"{SHORT[sid]} {detector.closest.get(sid, 0):.0%}" for sid in sweep.joints)
                + " of the tolerance")
    print(f"Log: {log_path}")
    return 0


def cmd_watch(args, cfg, bus):
    c = cfg["collision"]
    joints = args.joints or c["joints"]
    rate = c["rate"]
    check_joints(bus, joints)
    if args.hold:
        hold_here(bus, joints)
        print("Joints holding their pose (tools/teleop.py 't' releases them).")
    print(f"Load in % of full drive power, averaged over {c['smooth']} samples at "
          f"{rate:g}/s. Ctrl+C to stop.")
    averages = CollisionDetector(None, None, c["smooth"], 1, 1, 1, float("inf"))   # never trips
    peak = {sid: 0.0 for sid in joints}
    every = max(1, round(PRINT_EVERY * rate))
    t0, k = time.monotonic(), 0
    try:
        while args.duration is None or time.monotonic() - t0 < args.duration:
            parts = []
            for sid in joints:
                s = bus.read_state(sid)
                if s is None:
                    parts.append(f"{SHORT[sid]} (no reply)")
                    continue
                load = load_percent(s[2])
                avg = averages.update(k, {sid: load})[0][sid][1]
                peak[sid] = max(peak[sid], abs(load))
                parts.append(f"{SHORT[sid]} {s[0]:4d}: {avg:+5.1f} %")
            if k % every == 0:
                print(f"  {time.monotonic() - t0:5.1f} s   " + "   ".join(parts), flush=True)
            k += 1
            wait = t0 + k / rate - time.monotonic()
            if wait > 0:
                time.sleep(wait)
    except KeyboardInterrupt:
        pass
    print("Largest load seen: " + ", ".join(f"{SHORT[sid]} {peak[sid]:.1f} %" for sid in joints))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="command", required=True)
    p = sub.add_parser("record", help="teach a sweep by moving the arm by hand")
    p.add_argument("name")
    p.add_argument("--force", action="store_true", help="replace an existing sweep")
    p = sub.add_parser("learn", help="run the sweep in free air and save its baseline")
    p.add_argument("name")
    p.add_argument("--passes", type=int, help="free-air runs (default collision.passes)")
    p.add_argument("--graph", action="store_true", help="live current graph of every motor")
    p = sub.add_parser("run", help="run the sweep with collision detection")
    p.add_argument("name")
    p.add_argument("--repeat", type=int, default=1, help="run it this many times")
    p.add_argument("--graph", action="store_true", help="live current graph of every motor")
    p = sub.add_parser("watch", help="show live joint loads (no motion)")
    p.add_argument("--hold", action="store_true",
                   help="hold the joints in place first, so they carry the arm's weight")
    p.add_argument("--joints", type=int, nargs="+", metavar="ID",
                   help="servo IDs to watch (default collision.joints)")
    p.add_argument("--duration", type=float, help="stop after this many seconds")
    args = ap.parse_args()
    if getattr(args, "passes", None) is not None and args.passes < 2:
        ap.error("--passes must be at least 2")
    if getattr(args, "repeat", 1) < 1:
        ap.error("--repeat must be at least 1")

    cfg = load_config()
    try:
        library()        # compile the C++ detector now if needed, before the arm is involved
    except (RuntimeError, OSError) as e:
        sys.exit(f"Error: {e}")
    try:
        bus = Bus()
    except OSError as e:
        sys.exit(f"servo port unavailable ({e}) - is another servo program running?")
    share_currents(bus, cfg, "collision_sweep.py")    # for tools/current_graph.py elsewhere
    commands = {"record": cmd_record, "learn": cmd_learn, "run": cmd_run, "watch": cmd_watch}
    graph = None
    try:
        if getattr(args, "graph", False):
            graph = graph_from_config(bus, cfg).start()     # only reads the servos
        return commands[args.command](args, cfg, bus) or 0
    except CollisionStop as e:
        print(f"\n*** STOPPED: {e}")
        return 1
    except (ValueError, RuntimeError, FileNotFoundError) as e:
        print(f"Error: {e}")
        return 1
    except KeyboardInterrupt:
        print("\nStopped (the arm holds where it is).")
        return 1
    except ConnectionError as e:
        print(f"\n!!! {e}")
        return 1
    finally:
        if graph:
            graph.stop()     # before the bus closes
        bus.close()          # joints that were holding keep holding


if __name__ == "__main__":
    sys.exit(main())
