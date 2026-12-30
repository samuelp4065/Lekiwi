#!/usr/bin/env python3
"""
Find the most sensitive collision detector settings that give no false alarms, by
replaying recorded runs with many settings. It only reads files: the arm never moves.

    python tools/tune_collision.py list                 # every recorded run and its label
    python tools/tune_collision.py label RUN touch      # something really touched the arm
    python tools/tune_collision.py label RUN free       # nothing touched it
    python tools/tune_collision.py label RUN ignore     # don't use this run
    python tools/tune_collision.py                      # find the best settings
    python tools/tune_collision.py --apply              # ... and write them to config.json

RUN is a name from 'list'. Several names can be given at once. If the arm was touched
but didn't stop, say when: label RUN touch --at 4.2 (seconds into the run).

It tunes collision.smooth, n_sigma and floor. confirm and max_load stay as they are,
because arm_ik.py and the ROS driver use them too.

How settings are judged:
  - free runs, and the passes saved by 'learn', must not trigger. Each learn pass is
    checked against a baseline made from the other passes.
  - touch runs must trigger near the touch. Triggering long before it is a false alarm.
  - the winner stops earliest on average. Between settings within one sample of
    that, the one farthest from a false alarm wins.
A log ends where the arm stopped, so a setting that would have stopped later than the
recorded run counts as a miss: nobody knows what it would have done.
"""
import argparse
import csv
import glob
import json
import os
import sys
import time

if not __package__:   # started as a file (e.g. python tools/teleop.py): make the project importable
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from config import CONFIG_PATH, load_config
from robot.collision import CollisionDetector, Sweep, baseline_from, joint_name, load_baseline

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SWEEPS_DIR = os.path.join(ROOT, "sweeps")
SMOOTH = (1, 2, 3, 4, 5, 6, 8, 10, 12)
N_SIGMA = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
FLOOR = tuple(np.arange(1.0, 10.01, 0.25))
BEFORE_STOP = 1.0       # s: a touch began at most this long before the arm stopped
BEFORE_AT = 0.5         # s: slack on a time typed with --at
ENOUGH = 10             # runs of each kind for a result worth trusting


# ---- recorded runs ----------------------------------------------------------

class Run:
    """One recorded motion. loads = {sid: [load % per sample]}; passes = the free-air
    passes to compare it with; touch = None (free air) or the first sample at which
    triggering is right."""

    def __init__(self, name, loads, passes, joints, touch=None):
        self.name, self.loads, self.passes = name, loads, passes
        self.joints, self.touch = joints, touch
        self.n = len(loads[joints[0]])


def labels_path():
    return os.path.join(SWEEPS_DIR, "labels.json")


def read_labels():
    if not os.path.exists(labels_path()):
        return {}
    with open(labels_path()) as f:
        return json.load(f)


def read_logs():
    """{run name: {"sweep", "time", "rows", "stop"}}; a log made with --repeat holds several runs."""
    logs = {}
    for path in sorted(glob.glob(os.path.join(SWEEPS_DIR, "logs", "*.csv"))):
        name = os.path.basename(path)[:-4]
        sweep, day, clock = name.rsplit("-", 2)
        with open(path, newline="") as f:
            rows = [r for r in csv.DictReader(f) if r.get("hit") is not None]   # skip a cut-off line
        for number in dict.fromkeys(r["run"] for r in rows):
            mine = [r for r in rows if r["run"] == number]
            stop = mine[-1]["hit"] and float(mine[-1]["t"])
            logs[name if number == "1" else f"{name}/{number}"] = {
                "sweep": sweep, "time": time.strptime(day + clock, "%Y%m%d%H%M%S"),
                "rows": mine, "stop": stop if mine[-1]["hit"] else None}
    return logs


def collect(rate):
    """(runs to judge settings with, notes about what was left out)"""
    runs, notes, baselines = [], [], {}
    for path in sorted(glob.glob(os.path.join(SWEEPS_DIR, "*.baseline.json"))):
        name = os.path.basename(path)[:-len(".baseline.json")]
        try:
            sweep = Sweep.load(os.path.join(SWEEPS_DIR, f"{name}.json"), name=name)
            passes, info = load_baseline(path, sweep, rate)
        except (ValueError, OSError) as e:
            notes.append(f"sweep '{name}' left out: {e}")
            continue
        baselines[name] = (sweep.joints, passes, time.strptime(info["learned"], "%Y-%m-%d %H:%M:%S"))
        if len(passes) >= 3:
            for i, held_out in enumerate(passes):
                runs.append(Run(f"{name} learn pass {i + 1}", held_out,
                                passes[:i] + passes[i + 1:], sweep.joints))
    labels, unlabeled = read_labels(), 0
    for name, log in read_logs().items():
        label = labels.get(name)
        if label is None:
            unlabeled += 1
            continue
        if label["label"] == "ignore" or log["sweep"] not in baselines:
            continue
        joints, passes, learned = baselines[log["sweep"]]
        if log["time"] < learned:
            notes.append(f"{name} left out: the sweep was learned again after it")
            continue
        if any(f"load_{sid}" not in log["rows"][0] for sid in joints):
            notes.append(f"{name} left out: it recorded other joints")
            continue
        touch = None
        if label["label"] == "touch":
            begin = label["at"] - BEFORE_AT if "at" in label else log["stop"] - BEFORE_STOP
            touch = max(0, round(begin * rate))
        loads = {sid: [float(r[f"load_{sid}"]) for r in log["rows"]] for sid in joints}
        runs.append(Run(name, loads, passes, joints, touch))
    if unlabeled:
        notes.append(f"{unlabeled} runs have no label and were left out (see 'list')")
    return runs, notes


# ---- judging settings ---------------------------------------------------------

def residuals(run, smooth, jitter):
    """(|residual|, spread), each samples x joints, from the real C++ detector."""
    mean, spread = baseline_from(run.passes, run.joints, smooth, jitter)
    det = CollisionDetector(mean, spread, smooth, 1.0, 1.0, 1, float("inf"))
    resid = np.empty((run.n, len(run.joints)))
    for k in range(run.n):
        rows, _ = det.update(k, {sid: run.loads[sid][k] for sid in run.joints})
        resid[k] = [abs(rows[sid][4]) for sid in run.joints]
    last = len(mean[run.joints[0]]) - 1
    at = np.minimum(np.arange(run.n), last)
    return resid, np.array([spread[sid] for sid in run.joints]).T[at]


def judge(runs, settings, jitter, confirm):
    """Replay every run with every setting. Returns (closest, found, worst_at):
    closest[s, r] = how near run r came to a false alarm (above 1 = it would have triggered),
    found[s, r] = sample where a touch triggers (-1 = missed, or a free run),
    worst_at[s, r] = (sample, joint index) of the closest moment."""
    shape = (len(settings), len(runs))
    closest, found = np.zeros(shape), np.full(shape, -1)
    worst_at = np.zeros(shape + (2,), int)
    for r, run in enumerate(runs):
        cache = {}
        quiet = run.n if run.touch is None else min(run.touch, run.n)
        for s, (smooth, n_sigma, floor) in enumerate(settings):
            if smooth not in cache:
                cache[smooth] = residuals(run, smooth, jitter)
            resid, spread = cache[smooth]
            ratio = resid / (floor + n_sigma * spread)
            held = ratio.copy()             # smallest ratio of the last `confirm` samples
            for back in range(1, confirm):
                held[back:] = np.minimum(held[back:], ratio[:-back])
            held[:confirm - 1] = 0
            if quiet:
                k, j = np.unravel_index(np.argmax(held[:quiet]), held[:quiet].shape)
                closest[s, r], worst_at[s, r] = held[k, j], (k, j)
            if run.touch is not None:
                hits = np.flatnonzero((held[quiet:] > 1).any(axis=1))
                if len(hits):
                    found[s, r] = quiet + hits[0]
    return closest, found, worst_at


def pick(closest, found, touch, margin):
    """Index of the best setting, or None. touch[r]: is run r a touch?"""
    good = (closest <= margin).all(axis=1) & (found[:, touch] >= 0).all(axis=1)
    if not good.any():
        return None
    average = found[:, touch].mean(axis=1) if touch.any() else np.zeros(len(found))
    average = np.where(good, average, np.inf)
    near = average <= average.min() + 1
    return int(np.argmin(np.where(near, closest.max(axis=1), np.inf)))


def first_hit(run, setting, jitter, confirm):
    """Sample where the real detector stops this run, or -1."""
    smooth, n_sigma, floor = setting
    det = CollisionDetector(*baseline_from(run.passes, run.joints, smooth, jitter),
                            smooth, n_sigma, floor, confirm, float("inf"))
    for k in range(run.n):
        if det.update(k, {sid: run.loads[sid][k] for sid in run.joints})[1]:
            return k
    return -1


# ---- commands -----------------------------------------------------------------

def cmd_list():
    logs, labels = read_logs(), read_labels()
    if not logs:
        print("No recorded runs yet: python tools/collision_sweep.py run NAME")
        return 0
    for name, log in logs.items():
        end = f"stopped at {log['stop']:5.2f} s" if log["stop"] is not None else "ran to the end  "
        label = labels.get(name, {})
        at = f" at {label['at']:g} s" if "at" in label else ""
        print(f"  {name:28s} {end}   {label.get('label', '(no label)')}{at}")
    return 0


def cmd_label(args):
    logs, labels = read_logs(), read_labels()
    for name in args.runs:
        if name not in logs:
            raise ValueError(f"no run '{name}' - see: python tools/tune_collision.py list")
        if args.label == "touch" and args.at is None and logs[name]["stop"] is None:
            raise ValueError(f"{name} didn't stop, so say when it was touched: --at SECONDS")
        labels[name] = {"label": args.label}
        if args.at is not None:
            if args.label != "touch":
                raise ValueError("--at only goes with 'touch'")
            labels[name]["at"] = args.at
    with open(labels_path(), "w") as f:
        json.dump(labels, f, indent=2)
        f.write("\n")
    print(f"Labeled {len(args.runs)} run(s) as {args.label}.")
    return 0


def describe(title, s, settings, runs, result, touch, rate):
    closest, found, worst_at = result
    smooth, n_sigma, floor = settings[s]
    alarms, missed = int((closest[s] > 1).sum()), int((found[s, touch] < 0).sum())
    print(f"\n{title}: smooth {smooth}, n_sigma {n_sigma:g}, floor {floor:g}")
    print(f"  false alarms: {alarms} of {len(runs)} runs   touches missed: {missed} of {touch.sum()}")
    r = int(np.argmax(closest[s]))
    k, j = worst_at[s, r]
    print(f"  closest to a false alarm: {closest[s, r]:.0%} of the tolerance "
          f"({runs[r].name}, {joint_name(runs[r].joints[j])}, at {k / rate:.1f} s)")


def cmd_tune(args, cfg):
    c = cfg["collision"]
    rate, jitter, confirm = c["rate"], c["jitter"], c["confirm"]
    runs, notes = collect(rate)
    for note in notes:
        print(f"note: {note}")
    touch = np.array([run.touch is not None for run in runs], bool)
    n_touch, n_free = int(touch.sum()), int((~touch).sum())
    if not n_touch or not n_free:
        raise ValueError(f"need at least one touch and one free run, have {n_touch} and {n_free}")

    current = (c["smooth"], c["n_sigma"], c["floor"])
    settings = [current] + [(s, n, float(f)) for s in SMOOTH for n in N_SIGMA for f in FLOOR]
    print(f"Replaying {n_free} free and {n_touch} touch runs with {len(settings)} settings ...")
    result = judge(runs, settings, jitter, confirm)
    closest, found, _ = result
    describe("Now", 0, settings, runs, result, touch, rate)
    best = pick(closest, found, touch, args.margin)
    if best is None:
        print(f"\nNo setting catches every touch while staying under {args.margin:.0%} of the tolerance "
              "in free air.\nCheck the labels, or allow less room with --margin (at most 1).")
        return 1
    describe("Best", best, settings, runs, result, touch, rate)

    # The fast search above must agree with the detector that really runs.
    for r, run in enumerate(runs):
        k = first_hit(run, settings[best], jitter, confirm)
        if k != found[best, r]:
            raise RuntimeError(f"replay disagrees with the detector on {run.name} - please report this")

    both = touch & (found[0] >= 0) & (closest[0] <= 1)
    if both.any():
        gain = (found[0, both] - found[best, both]).mean() / rate
        print(f"  stops {abs(gain):.2f} s {'earlier' if gain >= 0 else 'later'} than now, on average "
              f"({both.sum()} touches)")

    # Choose again without each run in turn, then try the choice on the run left out.
    alarms = missed = none = 0
    for r in range(len(runs)):
        keep = np.arange(len(runs)) != r
        if not touch[keep].any():
            none += 1
            continue
        s = pick(closest[:, keep], found[:, keep], touch[keep], args.margin)
        if s is None:
            none += 1
        else:
            alarms += closest[s, r] > 1
            missed += touch[r] and found[s, r] < 0
    print(f"  on runs it wasn't tuned on: {alarms} false alarms, {missed} touches missed "
          f"({len(runs) - none} of {len(runs)} runs could be tried)")
    if n_touch < ENOUGH or n_free < ENOUGH:
        print(f"\nWARNING: only {n_free} free and {n_touch} touch runs. Record at least {ENOUGH} of each, "
              "with touches in different places, before trusting this.")

    smooth, n_sigma, floor = settings[best]
    values = {"smooth": smooth, "n_sigma": n_sigma, "floor": floor}
    if not args.apply:
        print(f'\nFor config.json (or run again with --apply):\n  "collision": {json.dumps(values)}')
        return 0
    user = {}
    if os.path.exists(CONFIG_PATH):
        with open(CONFIG_PATH) as f:
            user = json.load(f)
    user.setdefault("collision", {}).update(values)
    with open(CONFIG_PATH, "w") as f:
        json.dump(user, f, indent=2)
        f.write("\n")
    load_config()
    print(f"\nSaved to config.json. Before: smooth {current[0]}, n_sigma {current[1]:g}, floor {current[2]:g}")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--apply", action="store_true", help="write the best settings to config.json")
    ap.add_argument("--margin", type=float, default=0.95,
                    help="how near a free run may come to a false alarm (1 = just not triggering)")
    sub = ap.add_subparsers(dest="command")
    sub.add_parser("list", help="show every recorded run and its label")
    p = sub.add_parser("label", help="say what happened in a run")
    p.add_argument("runs", nargs="+", metavar="RUN")
    p.add_argument("label", choices=("touch", "free", "ignore"))
    p.add_argument("--at", type=float, help="when it was touched, seconds into the run")
    args = ap.parse_args()
    if not 0 < args.margin <= 1:
        ap.error("--margin must be above 0 and at most 1")
    try:
        if args.command == "list":
            return cmd_list()
        if args.command == "label":
            return cmd_label(args)
        return cmd_tune(args, load_config())
    except (ValueError, RuntimeError, OSError) as e:
        print(f"Error: {e}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
