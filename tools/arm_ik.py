#!/usr/bin/env python3
"""
Move the arm with inverse kinematics: say where the fingertips should go, and it
works out the joint angles and moves the tip there in a straight line.

    python tools/arm_ik.py                     # type commands; nothing moves until you do
    python tools/arm_ik.py where               # one command, then quit
    python tools/arm_ik.py --dry-run           # plan only: shows the joint angles, never moves
    python tools/arm_ik.py jog                 # move the tip with the keyboard right away
    python tools/arm_ik.py --ros               # through the ROS 2 driver (in the ros_env
                                               #   conda environment), next to other tools

Coordinates in cm, from the bottom of the arm's base under the shoulder's turning
axis: x forward (the robot's front), y left, z up. The tip is the point between
the fingertips. Pitch: 0 = gripper level, -90 = pointing straight down, +90 = up.

Commands:
  where                               where the tip is, and each joint's angle
  go X Y Z [pitch P|any] [roll R] [joint]
                                      straight line to X Y Z (pitch and roll stay unless given;
                                      "joint": get there with a joint move instead of a line)
  move DX DY DZ [pitch P|any] [roll R] [joint]   the same, relative to where the tip is now
  pitch P   /   roll R                turn the gripper; the tip stays where it is
  joints PAN LIFT ELBOW WRIST ROLL    joint move in degrees (0 0 0 0 0 = the calibration pose)
  ready                               joint move to a starting pose: tip at 25 0 12, pitch -30
  rest                                joint move back to the home pose (tools/home_pose.txt)
  open   /   close                    the gripper
  speed CM_PER_S                      straight-line speed
  jog                                 move the tip live with the keyboard (arrows, w / s, ...)
  help   /   quit

The arm has 5 joints plus the gripper: it can set the tip's position, the gripper's
pitch and its roll, but which way it points left/right follows the shoulder pan.

Safety: every move is planned completely before anything moves. The tip has to stay
inside arm_model.bounds (config.json) and the wrist above the base. Every joint's load
is checked while moving (collision.max_load), and Ctrl+C stops the arm where it is.
Keep people out of the arm's reach.
"""
import argparse
import curses
import math
import os
import shlex
import sys
import time

if not __package__:   # started as a file (e.g. python tools/teleop.py): make the project importable
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from config import load_config
from robot.collision import check_joints, freeze, hold_here, joint_name, load_percent
from robot.current_graph import share_currents
from robot.kinematics import JOINT_IDS, JOINT_LABELS, ArmModel, Unreachable
from robot.servo_bus import Bus

GRIPPER = 6
HOME_POSE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "home_pose.txt")
GRIPPER_TURN_SPEED = 45.0     # deg/s for pitch / roll changes
READY = ((0.25, 0.0, 0.12), -30.0, 0.0)   # tip (m), pitch, roll: the middle of the workspace
JOG_HELP = """
  arrow up / down     forward / back          i / k   tilt the gripper up / down
  arrow left / right  left / right            j / l   roll the wrist
  w / s               up / down               g       gripper open / close
  [ / ]               slower / faster         r       ready pose    h  home pose
  space               stop                    q       back to the prompt
  (tap a key for a small step, hold it to keep moving)
"""


def put(scr, row, col, text, attr=0):
    """addstr that clips to the window instead of crashing on small terminals."""
    h, w = scr.getmaxyx()
    if row >= h or col >= w:
        return
    try:
        scr.addstr(row, col, text[:w - col - 1], attr)
    except curses.error:
        pass


class Stopped(RuntimeError):
    """The arm was stopped on the way (load over the limit, a servo not answering)."""


def read_home_pose():
    pose = {}
    with open(HOME_POSE) as f:
        for line in f:
            if line.startswith("ID ") and ":" in line:
                sid, count = line[3:].split(":")
                pose[int(sid)] = int(count)
    return [pose[sid] for sid in JOINT_IDS]


def fmt_tip(p):
    return f"x {p[0] * 100:5.1f}  y {p[1] * 100:5.1f}  z {p[2] * 100:5.1f} cm"


class ArmIK:
    def __init__(self, cfg, bus, dry_run):
        self.cfg, self.bus, self.dry = cfg, bus, dry_run
        self.model = ArmModel.from_config(cfg)
        a = cfg["arm_model"]
        self.bounds = a["bounds"]
        self.tip_speed, self.joint_speed, self.rate = a["tip_speed"], a["joint_speed"], a["rate"]
        self.max_load, self.confirm = cfg["collision"]["max_load"], cfg["collision"]["confirm"]
        self.holding = False
        self.sim = None                              # simulated angles (dry run)
        if bus:
            check_joints(bus, JOINT_IDS + [GRIPPER])
        if dry_run:
            self.sim = self.read_angles() if bus else self.model.angles_from_counts(read_home_pose())

    # ---- reading ------------------------------------------------------------
    def read_angles(self):
        if self.sim is not None:
            return list(self.sim)
        counts = [self.bus.read_position(sid) for sid in JOINT_IDS]
        if None in counts:
            raise Stopped(f"{joint_name(JOINT_IDS[counts.index(None)])} did not answer")
        return self.model.angles_from_counts(counts)

    def where(self, short=False):
        angles = self.read_angles()
        pose = self.model.fk(angles)
        print(f"tip   {fmt_tip(pose.tip)}   pitch {pose.pitch:+5.0f}°   roll {pose.roll:+5.0f}°")
        if short:
            return pose
        print("joints " + "   ".join(f"{name} {a:+6.1f}°" for name, a in zip(JOINT_LABELS, angles)))
        for (lo, hi), a, sid in zip(self.model.limits_deg(), angles, JOINT_IDS):
            if not lo <= a <= hi:
                print(f"  note: {joint_name(sid)} is outside its limits ({lo:.0f}..{hi:.0f}°); "
                      "moves may bring it back inside, never farther out")
        if self.bus and not self.dry:
            g = self.bus.read_position(GRIPPER)
            print(f"gripper {g}  (open {self.cfg['gripper']['open']}, closed {self.cfg['gripper']['closed']})")
        return pose

    # ---- checks -------------------------------------------------------------
    def check_target(self, tip):
        for axis, value in zip("xyz", tip):
            lo, hi = self.bounds[axis]
            if not lo <= value * 100 <= hi:
                raise ValueError(f"{axis} = {value * 100:.1f} cm is outside arm_model.bounds.{axis} "
                                 f"({lo:g} to {hi:g} cm)")

    def check_path(self, path, start_tip_z):
        floor = min(self.bounds["z"][0], start_tip_z * 100)
        for q in path:
            pose = self.model.fk(q)
            if pose.wrist[2] < 0:
                raise ValueError("the wrist would go below the arm's base on the way")
            if pose.tip[2] * 100 < floor - 0.5:
                raise ValueError(f"the tip would dip to z = {pose.tip[2] * 100:.1f} cm on the way "
                                 f"(lowest allowed {self.bounds['z'][0]:g} cm)")

    # ---- moving -------------------------------------------------------------
    def _start_holding(self):
        if not self.dry and not self.holding:
            hold_here(self.bus, JOINT_IDS)           # goal = present position first: no jump
            self.holding = True

    def _send(self, q, prev):
        """Send joint angles q (deg) as goals, each joint just fast enough to arrive by
        the next update. prev: the counts sent last time. Returns the new counts."""
        goal = self.model.counts_from_angles(q)
        if self.dry:
            self.sim = list(q)
            return goal
        for sid, g, p in zip(JOINT_IDS, goal, prev):
            if g != p:
                self.bus.set_position(sid, g, max(20, int(abs(g - p) * self.rate * 1.3)), 0)
        return goal

    def _check_loads(self, over, missed):
        """Raise Stopped if a joint's load stays over collision.max_load or it stops answering.
        Through ROS the driver checks the loads itself: raise Stopped if it stopped the arm."""
        if self.dry:
            return
        if getattr(self.bus, "remote", False):
            event = self.bus.take_event()
            if event:
                raise Stopped(f"the ROS driver stopped the arm: {event.removeprefix('STOPPED: ')}")
            return
        for sid in JOINT_IDS:
            state = self.bus.read_state(sid)
            if state is None:
                missed[sid] = missed.get(sid, 0) + 1
                if missed[sid] >= 3:
                    raise Stopped(f"{joint_name(sid)} stopped answering")
                continue
            missed[sid] = 0
            load = load_percent(state[2])
            over[sid] = over.get(sid, 0) + 1 if abs(load) > self.max_load else 0
            if over[sid] >= self.confirm:
                raise Stopped(f"{joint_name(sid)} load {load:+.0f} % is over the "
                              f"{self.max_load:.0f} % limit - something in the way?")

    def execute(self, path, label):
        seconds = len(path) / self.rate
        if self.dry:
            self.sim = list(path[-1])
            print(f"(dry run) {label}: {len(path)} steps, {seconds:.1f} s, ends at " +
                  "  ".join(f"{n} {a:+.1f}°" for n, a in zip(JOINT_LABELS, path[-1])))
            return
        print(f"{label} ({seconds:.1f} s)...", flush=True)
        if getattr(self.bus, "remote", False):
            self.bus.take_event()                    # forget stops from before this move
        self._start_holding()
        prev = self.model.counts_from_angles(self.read_angles())
        over, missed = {}, {}
        t0 = time.monotonic()
        try:
            for k, q in enumerate(path):
                prev = self._send(q, prev)
                self._check_loads(over, missed)
                wait = t0 + (k + 1) / self.rate - time.monotonic()
                if wait > 0:
                    time.sleep(wait)
            end = time.monotonic() + 1.5             # let the joints settle on the last goal
            while time.monotonic() < end:
                now = [self.bus.read_position(sid) for sid in JOINT_IDS]
                if all(n is not None and abs(n - g) <= 10 for n, g in zip(now, prev)):
                    break
                time.sleep(0.03)
        except BaseException:
            freeze(self.bus, JOINT_IDS)
            raise

    def go(self, tip, pitch="keep", roll=None, joint=False):
        """Move the tip to `tip` (m): in a straight line, or with a joint move (joint=True).
        pitch "keep" = stay at the current pitch if possible, None = any pitch."""
        start = self.read_angles()
        now = self.model.fk(start)
        roll = now.roll if roll is None else roll
        tip = np.asarray(tip, dtype=float)
        self.check_target(tip)
        choices = [now.pitch, None] if pitch == "keep" else [pitch]
        for i, p in enumerate(choices):
            try:
                if joint:
                    plan = self.model.ik(tip, p, roll, seed=start, allow=start)
                else:
                    dist = float(np.linalg.norm(tip - now.tip))
                    end = self.model.ik(tip, p, roll, seed=start, allow=start)
                    turn = max(abs(self.model.fk(end).pitch - now.pitch), abs(roll - now.roll))
                    seconds = max(dist * 100 / self.tip_speed, turn / GRIPPER_TURN_SPEED, 0.4)
                    plan = self.model.plan_line(start, tip, p, roll,
                                                max(2, math.ceil(seconds * self.rate)))
                break
            except Unreachable as e:
                if i + 1 < len(choices):
                    print(f"  (the gripper can't stay at pitch {now.pitch:+.0f}° there: letting it tilt)")
                    continue
                near_limit = any(min(abs(a - lo), abs(a - hi)) < 8 for a, (lo, hi)
                                 in zip(start[1:4], self.model.limits_deg()[1:4]))
                if near_limit and not joint:
                    raise Unreachable(f"{e}. The arm is folded up against its limits: "
                                      "'ready' unfolds it first")
                raise
        if joint:
            self.joint_move(plan, "joint move to the target")
        else:
            self.check_path(plan, now.tip[2])
            label = f"moving the tip {dist * 100:.1f} cm in a straight line"
            if turn > 0.5:
                label += f", turning the gripper {turn:.0f}°"
            self.execute(plan, label)
            self.where(short=True)
        pose = self.model.fk(self.read_angles())
        miss = float(np.linalg.norm(pose.tip - tip))
        if not self.dry:
            print(f"      {miss * 100:.1f} cm from the target")

    def plan_joint_move(self, target, trusted=False, start=None):
        """Path (joint angles, one per update) of a joint move to `target`, checked.
        trusted: a known pose (the home pose), allowed even if slightly outside the limits."""
        start = self.read_angles() if start is None else start
        if not (self.model.within_limits(target, allow=start) or
                (trusted and self.model.within_limits(target, allow=target))):
            lims = ", ".join(f"{n} {lo:.0f}..{hi:.0f}" for n, (lo, hi)
                             in zip(JOINT_LABELS, self.model.limits_deg()))
            raise ValueError(f"outside the joint limits ({lims}°)")
        turn = max(abs(a - b) for a, b in zip(target, start))
        steps = max(2, math.ceil(max(turn / self.joint_speed, 0.4) * self.rate))
        path = self.model.plan_joints(start, target, steps)
        self.check_path(path, self.model.fk(start).tip[2])
        return path, turn

    def ready_angles(self, start):
        tip, pitch, roll = READY
        return self.model.ik(np.array(tip), pitch, roll, seed=start, allow=start)

    def joint_move(self, target, label, trusted=False):
        path, turn = self.plan_joint_move(target, trusted)
        self.execute(path, f"{label}, up to {turn:.0f}° per joint")
        self.where(short=True)

    def gripper(self, which, quiet=False):
        g = self.cfg["gripper"]
        if self.dry:
            if not quiet:
                print(f"(dry run) gripper {which}")
            return
        hold_here(self.bus, [GRIPPER])
        self.bus.set_position(GRIPPER, g[which], g["speed"], 50)

    # ---- keyboard jog ---------------------------------------------------------
    def jog(self):
        """Move the tip live with the keyboard (see JOG_HELP)."""
        if not sys.stdin.isatty():
            raise ValueError("jog needs a keyboard (run it in a terminal)")
        message = curses.wrapper(self._jog)
        if message:
            print(message)
        self.where(short=True)

    def _jog(self, scr):
        curses.curs_set(0)
        scr.nodelay(True)
        scr.keypad(True)
        q = self.read_angles()                   # the angles sent last (what the arm is doing)
        prev = self.model.counts_from_angles(q)
        pose = self.model.fk(q)
        target, t_pitch, t_roll = pose.tip.copy(), pose.pitch, pose.roll
        queue, queue_label = [], ""              # joint path being played (ready / home)
        speed = self.tip_speed
        over, missed = {}, {}
        if getattr(self.bus, "remote", False):
            self.bus.take_event()                    # forget stops from before the jog
        note, note_until = "", 0.0
        gripper = None
        if self.bus and not self.dry:
            g, cfg_g = self.bus.read_position(GRIPPER), self.cfg["gripper"]
            if g is not None:
                gripper = "open" if abs(g - cfg_g["open"]) < abs(g - cfg_g["closed"]) else "closed"
        lo = np.array([self.bounds[a][0] for a in "xyz"]) / 100
        hi = np.array([self.bounds[a][1] for a in "xyz"]) / 100
        roll_lo, roll_hi = self.model.limits_deg()[4]
        moves = {curses.KEY_UP: (0, 1), curses.KEY_DOWN: (0, -1),
                 curses.KEY_LEFT: (1, 1), curses.KEY_RIGHT: (1, -1),
                 ord("w"): (2, 1), curses.KEY_PPAGE: (2, 1),
                 ord("s"): (2, -1), curses.KEY_NPAGE: (2, -1)}
        next_t = time.monotonic()

        def say(text, seconds=3.0):
            nonlocal note, note_until
            note, note_until = text, time.monotonic() + seconds

        def stop_here():
            nonlocal target, t_pitch, t_roll, queue
            here = self.model.fk(q)
            target, t_pitch, t_roll, queue = here.tip.copy(), here.pitch, here.roll, []

        try:
            while True:
                now_pose = self.model.fk(q)
                step = min(0.01, max(0.002, speed / 100 * 0.15))     # m per key press
                lead = max(step * 1.2, speed / 100 * 0.25)           # how far ahead the target may be
                # -- keys --
                while True:
                    key = scr.getch()
                    if key == -1:
                        break
                    if key == 27:                        # an arrow curses didn't decode: ESC [ A
                        first, last = scr.getch(), scr.getch()
                        arrows = {ord("A"): curses.KEY_UP, ord("B"): curses.KEY_DOWN,
                                  ord("C"): curses.KEY_RIGHT, ord("D"): curses.KEY_LEFT}
                        key = arrows.get(last, -1) if first in (ord("["), ord("O")) else -1
                    if key == ord("q"):
                        return ""
                    if key in moves:
                        axis, sign = moves[key]
                        queue = []
                        target[axis] += sign * step
                        clipped = np.clip(target, lo, hi)
                        if not np.allclose(clipped, target):
                            say("edge of the allowed area (arm_model.bounds)")
                        target = clipped
                        ahead = target - now_pose.tip
                        if np.linalg.norm(ahead) > lead:             # don't run on after the key
                            target = now_pose.tip + ahead * lead / np.linalg.norm(ahead)
                    elif key in (ord("i"), ord("k")):
                        queue = []
                        t_pitch += 3.0 if key == ord("i") else -3.0
                        t_pitch = max(now_pose.pitch - 10, min(now_pose.pitch + 10, t_pitch))
                    elif key in (ord("j"), ord("l")):
                        queue = []
                        t_roll += 5.0 if key == ord("l") else -5.0
                        t_roll = max(roll_lo, min(roll_hi, max(now_pose.roll - 15,
                                                               min(now_pose.roll + 15, t_roll))))
                    elif key == ord(" "):
                        stop_here()
                        say("stopped")
                    elif key in (ord("["), ord("]")):
                        speed = max(0.5, min(8.0, speed * (1.5 if key == ord("]") else 1 / 1.5)))
                        say(f"speed {speed:.1f} cm/s")
                    elif key == ord("g"):
                        gripper = "closed" if gripper == "open" else "open"
                        self.gripper(gripper, quiet=True)
                        say(f"gripper {gripper}")
                    elif key in (ord("r"), ord("h")):
                        try:
                            if key == ord("r"):
                                path, _ = self.plan_joint_move(self.ready_angles(q), start=q)
                                queue_label = "unfolding to the ready pose"
                            else:
                                home = self.model.angles_from_counts(read_home_pose())
                                path, _ = self.plan_joint_move(home, trusted=True, start=q)
                                queue_label = "going to the home pose"
                            queue = path
                        except (Unreachable, ValueError) as e:
                            say(f"can't: {e}", 5)

                # -- one step of motion --
                q_new, finished = None, False
                if queue:
                    q_new = queue.pop(0)
                    finished = not queue
                else:
                    ahead = target - now_pose.tip
                    dist = float(np.linalg.norm(ahead))
                    most = speed / 100 / self.rate
                    if dist > most:
                        ahead *= most / dist
                    turn = GRIPPER_TURN_SPEED / self.rate
                    dp = max(-turn, min(turn, t_pitch - now_pose.pitch))
                    dr = max(-turn, min(turn, t_roll - now_pose.roll))
                    if dist > 1e-4 or abs(dp) > 0.05 or abs(dr) > 0.05:
                        goal_tip = now_pose.tip + ahead
                        try:
                            try:
                                q_new = self.model.ik(goal_tip, now_pose.pitch + dp, now_pose.roll + dr,
                                                      seed=q, only_seed=True, allow=q)
                            except Unreachable:
                                q_new = self.model.ik(goal_tip, now_pose.pitch + dp,
                                                      now_pose.roll + dr, seed=q, allow=q)
                            if max(abs(a - b) for a, b in zip(q_new, q)) > 6:
                                raise Unreachable("a joint would have to flip around")
                            if self.model.fk(q_new).wrist[2] < 0:
                                raise Unreachable("the wrist would go below the arm's base")
                        except Unreachable as e:
                            q_new = None
                            stop_here()
                            hint = (" - try tilting with i / k" if "pitch" in str(e) else "")
                            say(f"can't go further that way ({e}){hint}")
                if q_new is not None:
                    self._start_holding()
                    prev = self._send(q_new, prev)
                    q = q_new
                if finished:
                    stop_here()                          # the jog continues from the new pose
                if self.holding:
                    try:
                        self._check_loads(over, missed)
                    except Stopped as e:
                        freeze(self.bus, JOINT_IDS)
                        q = self.read_angles()
                        prev = self.model.counts_from_angles(q)
                        stop_here()
                        say(f"STOPPED: {e}", 8)

                # -- screen --
                self._draw_jog(scr, q, speed, gripper, queue_label if queue else "",
                               note if time.monotonic() < note_until else "")
                next_t += 1.0 / self.rate
                wait = next_t - time.monotonic()
                if wait > 0:
                    time.sleep(wait)
                else:
                    next_t = time.monotonic()
        except KeyboardInterrupt:
            return ""
        finally:
            if self.holding and not self.dry:
                freeze(self.bus, JOINT_IDS)          # stop exactly where it is

    def _draw_jog(self, scr, q, speed, gripper, moving, note):
        pose = self.model.fk(q)
        scr.erase()
        put(scr, 0, 0, "Keyboard jog: move the arm's fingertips"
            + ("        DRY RUN: nothing moves" if self.dry else ""), curses.A_BOLD)
        put(scr, 2, 0, f"tip   {fmt_tip(pose.tip)}    pitch {pose.pitch:+5.0f}°    roll {pose.roll:+5.0f}°")
        put(scr, 3, 0, "joints " + "  ".join(f"{n} {a:+6.1f}°" for n, a in zip(JOINT_LABELS, q)))
        put(scr, 4, 0, f"speed {speed:.1f} cm/s" + (f"    gripper {gripper}" if gripper else ""))
        for i, line in enumerate(JOG_HELP.strip("\n").splitlines()):
            put(scr, 6 + i, 0, line, curses.A_DIM)
        row = 7 + len(JOG_HELP.strip("\n").splitlines())
        if moving:
            put(scr, row, 0, moving + "...  (space stops)", curses.A_BOLD)
        if note:
            put(scr, row + 1, 0, note, curses.A_BOLD if note.startswith("STOPPED") else curses.A_NORMAL)
        scr.refresh()

    # ---- commands -----------------------------------------------------------
    def command(self, line):
        """Run one command. Returns False to quit."""
        words = shlex.split(line.lower())
        if not words:
            return True
        cmd, args = words[0], words[1:]

        def numbers(n):
            if len(args) < n:
                raise ValueError(f"'{cmd}' needs {n} numbers")
            try:
                return [float(v) for v in args[:n]]
            except ValueError:
                raise ValueError(f"'{cmd}' needs {n} numbers")

        def options(rest):
            pitch, roll, joint, i = "keep", None, False, 0
            while i < len(rest):
                if rest[i] == "joint":
                    joint, i = True, i + 1
                elif rest[i] in ("pitch", "roll") and i + 1 < len(rest):
                    if rest[i] == "pitch":
                        pitch = None if rest[i + 1] == "any" else float(rest[i + 1])
                    else:
                        roll = float(rest[i + 1])
                    i += 2
                else:
                    raise ValueError(f"don't understand '{rest[i]}' "
                                     "(use: pitch P, pitch any, roll R, joint)")
            return pitch, roll, joint

        if cmd in ("quit", "exit", "q"):
            return False
        if cmd in ("help", "?"):
            print(__doc__[__doc__.index("Commands:"):__doc__.index("Safety:")].rstrip())
        elif cmd == "where":
            self.where()
        elif cmd == "go":
            x, y, z = numbers(3)
            self.go(np.array([x, y, z]) / 100, *options(args[3:]))
        elif cmd == "move":
            dx, dy, dz = numbers(3)
            here = self.model.fk(self.read_angles()).tip
            self.go(here + np.array([dx, dy, dz]) / 100, *options(args[3:]))
        elif cmd == "pitch":
            if args and args[0] == "any":
                raise ValueError("give an angle, e.g. 'pitch -45'")
            self.go(self.model.fk(self.read_angles()).tip, pitch=numbers(1)[0])
        elif cmd == "roll":
            self.go(self.model.fk(self.read_angles()).tip, roll=numbers(1)[0])
        elif cmd == "joints":
            self.joint_move(numbers(5), "joint move")
        elif cmd == "ready":
            tip, pitch, roll = READY
            self.go(np.array(tip), pitch, roll, joint=True)
        elif cmd == "rest":
            self.joint_move(self.model.angles_from_counts(read_home_pose()), "back to the home pose",
                            trusted=True)
        elif cmd in ("open", "close"):
            self.gripper("open" if cmd == "open" else "closed")
        elif cmd == "jog":
            self.jog()
        elif cmd == "speed":
            v = numbers(1)[0]
            if not 0.5 <= v <= 10:
                raise ValueError("speed must be 0.5 to 10 cm/s")
            self.tip_speed = v
            print(f"straight-line speed {v:g} cm/s")
        else:
            raise ValueError(f"unknown command '{cmd}' - type help")
        return True

    def run(self, line):
        try:
            return self.command(line)
        except Unreachable as e:
            print(f"can't: {e}")
        except ValueError as e:
            print(f"can't: {e}")
        except Stopped as e:
            print(f"*** STOPPED: {e}")
        except KeyboardInterrupt:
            print("\nstopped - the arm holds where it is")
        return True


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true", help="plan and print, never move")
    ap.add_argument("--ros", action="store_true",
                    help="move the arm through the ROS 2 driver (ros/servo_driver.py) instead of "
                         "the servo port; run in the ros_env conda environment")
    ap.add_argument("command", nargs=argparse.REMAINDER, help="one command to run, then quit")
    args = ap.parse_args()
    cfg = load_config()
    bus = None
    if args.ros:
        try:
            from ros.ros_bus import RosBus
        except ImportError:
            sys.exit("--ros needs ROS 2: conda activate ros_env (then run this again)")
        try:
            bus = RosBus(cfg, "arm_ik")
        except ConnectionError as e:
            sys.exit(str(e))
    else:
        try:
            bus = Bus()
        except OSError as e:
            if not args.dry_run:
                sys.exit(f"servo port unavailable ({e}) - is another servo program running? "
                         "(if it's ros/servo_driver.py, add --ros)")
            print("(no servo bus: dry run starts from the home pose)")
        if bus:
            share_currents(bus, cfg, "arm_ik.py")    # for tools/current_graph.py in another terminal
    try:
        arm = ArmIK(cfg, bus, args.dry_run)
        if args.command:
            arm.run(" ".join(args.command))
        else:
            print("Inverse kinematics: type 'help' for commands, 'quit' to leave."
                  + ("  DRY RUN: nothing moves." if args.dry_run else ""))
            arm.where()
            while True:
                try:
                    line = input("arm> ")
                except (EOFError, KeyboardInterrupt):
                    print()
                    break
                if not arm.run(line):
                    break
    except (RuntimeError, ValueError, FileNotFoundError) as e:
        print(f"Error: {e}")
        return 1
    except ConnectionError as e:
        print(f"!!! {e}")
        return 1
    finally:
        if bus:
            bus.close()
    if bus and not args.dry_run:
        print("The arm holds its pose." + ("" if args.ros else " (tools/teleop.py 't' releases it)"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
