#!/usr/bin/env python3
"""
Keyboard teleop for Feetech serial bus servos with adjustable step size and speed.

    python3 tools/teleop.py
    python3 tools/teleop.py --step 50 --speed 300 --accel 20

Keys:
    UP / DOWN      select servo
    LEFT / RIGHT   move selected servo by -step / +step
    + / -          step size x2 / /2        s   type an exact step size
    ] / [          speed x2 / /2            v   type an exact speed
    c              send selected servo to center (2048)
    t              toggle torque (off = move the joint by hand)
    r              re-sync goals to current positions
    q              quit
"""
import argparse
import curses
import os
import sys

if not __package__:   # started as a file (e.g. python tools/teleop.py): make the project importable
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config import load_config
from robot.current_graph import share_currents
from robot.servo_bus import (Bus, BAUDS, POS_CENTER, SPEED_MAX, counts_to_deg,
                       ADDR_OPERATING_MODE, ADDR_TORQUE_ENABLE)

WHEEL_MODE = 1   # continuous rotation: a position command would make it spin

STEP_MIN, STEP_MAX = 1, 1024
SPEED_MIN = 10


def prompt_number(stdscr, row, label, lo, hi):
    """Ask for a number on the bottom line; returns None if cancelled/invalid."""
    stdscr.timeout(-1)
    curses.echo()
    curses.curs_set(1)
    stdscr.move(row, 0)
    stdscr.clrtoeol()
    stdscr.addstr(row, 0, f"{label} ({lo}-{hi}, Enter to confirm): ")
    try:
        text = stdscr.getstr().decode().strip()
        value = int(text)
        return value if lo <= value <= hi else None
    except ValueError:
        return None
    finally:
        curses.noecho()
        curses.curs_set(0)
        stdscr.timeout(100)


def put(stdscr, row, col, text, attr=curses.A_NORMAL):
    """addstr that clips to the window instead of crashing on small terminals."""
    h, w = stdscr.getmaxyx()
    if row >= h or col >= w:
        return
    try:
        stdscr.addstr(row, col, text[:w - col - 1], attr)
    except curses.error:
        pass


def ui(stdscr, bus, ids, step, speed, accel):
    curses.curs_set(0)
    stdscr.timeout(100)
    sel = 0
    goal = {i: bus.read_position(i) for i in ids}
    torque = {i: bus.read_byte(i, ADDR_TORQUE_ENABLE) == 1 for i in ids}
    # Wheel-mode servos (the LeKiwi wheels) are read-only here: moving them like a
    # joint makes them spin nonstop. Only "t" (power OFF) is allowed, as an emergency stop.
    wheels = {i for i in ids if bus.read_byte(i, ADDR_OPERATING_MODE) == WHEEL_MODE}
    msg = (f"IDs {sorted(wheels)} are wheels: read-only (t turns their power off)"
           if wheels else "")

    while True:
        stdscr.erase()
        put(stdscr, 0, 0, "Servo teleop", curses.A_BOLD)
        put(stdscr, 1, 0, f"  Step : {step:5d} counts  ({counts_to_deg(step):5.1f} deg)"
                            "    + / - x2 /2   [s] type")
        put(stdscr, 2, 0, f"  Speed: {speed:5d} steps/s ({counts_to_deg(speed):5.0f} deg/s)"
                            "  ] / [ x2 /2   [v] type")
        put(stdscr, 3, 0, "  Arrows: select/move   c: center   t: torque   "
                            "r: re-sync   q: quit", curses.A_DIM)
        put(stdscr, 5, 0, "     ID   present    goal    angle   torque", curses.A_BOLD)
        for row, sid in enumerate(ids):
            pos = bus.read_position(sid)
            angle = f"{counts_to_deg(pos):6.1f}°" if pos is not None else "   ---"
            line = (f"  {'>' if row == sel else ' '}  {sid:3d}   {str(pos):>7}   "
                    f"{str(goal[sid]):>5}   {angle}   {'ON ' if torque[sid] else 'off'}"
                    f"{'   wheel (read-only)' if sid in wheels else ''}")
            put(stdscr, 6 + row, 0, line,
                          curses.A_REVERSE if row == sel else curses.A_NORMAL)
        h, w = stdscr.getmaxyx()
        msg_row = min(7 + len(ids), h - 1)
        if h < 8 + len(ids) or w < 80:
            msg = msg or f"(terminal {w}x{h} is small - enlarge to {80}x{8 + len(ids)})"
        put(stdscr, msg_row, 0, msg)
        stdscr.refresh()

        key = stdscr.getch()
        sid = ids[sel]
        msg = ""
        if key in (ord("q"), 27):
            break
        elif key == curses.KEY_UP:
            sel = (sel - 1) % len(ids)
        elif key == curses.KEY_DOWN:
            sel = (sel + 1) % len(ids)
        elif sid in wheels and key in (curses.KEY_LEFT, curses.KEY_RIGHT, ord("c")):
            msg = f"ID {sid} is a wheel - not moved from teleop (use arm_follow.py)"
        elif sid in wheels and key == ord("t"):
            bus.set_wheel_speed(sid, 0)       # emergency stop: zero speed, power off
            bus.set_torque(sid, False)
            torque[sid] = False
            msg = f"ID {sid} (wheel) stopped, power off"
        elif key in (curses.KEY_LEFT, curses.KEY_RIGHT):
            if goal[sid] is None:
                goal[sid] = bus.read_position(sid) or POS_CENTER
            delta = step if key == curses.KEY_RIGHT else -step
            if not torque[sid]:
                bus.set_torque(sid, True)
                torque[sid] = True
            goal[sid] = bus.set_position(sid, goal[sid] + delta, speed, accel)
        elif key in (ord("+"), ord("=")):
            step = min(step * 2, STEP_MAX)
        elif key in (ord("-"), ord("_")):
            step = max(step // 2, STEP_MIN)
        elif key == ord("]"):
            speed = min(speed * 2, SPEED_MAX)
        elif key == ord("["):
            speed = max(speed // 2, SPEED_MIN)
        elif key == ord("s"):
            v = prompt_number(stdscr, msg_row, "Step size", STEP_MIN, STEP_MAX)
            step, msg = (v, f"step = {v}") if v else (step, "step unchanged")
        elif key == ord("v"):
            v = prompt_number(stdscr, msg_row, "Speed", SPEED_MIN, SPEED_MAX)
            speed, msg = (v, f"speed = {v}") if v else (speed, "speed unchanged")
        elif key == ord("c"):
            bus.set_torque(sid, True)
            torque[sid] = True
            goal[sid] = bus.set_position(sid, POS_CENTER, speed, accel)
            msg = f"ID {sid} -> center"
        elif key == ord("t"):
            torque[sid] = not torque[sid]
            bus.set_torque(sid, torque[sid])
            if torque[sid]:  # hold where it is now, don't jump
                goal[sid] = bus.set_position(sid, bus.read_position(sid), speed, accel)
            msg = f"ID {sid} torque {'ON' if torque[sid] else 'off'}"
        elif key == ord("r"):
            goal = {i: bus.read_position(i) for i in ids}
            msg = "goals re-synced to current positions"


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="servo adapter (default: find automatically)")
    ap.add_argument("--baud", type=int, default=1000000, choices=sorted(BAUDS))
    ap.add_argument("--max-id", type=int, default=20, help="scan IDs 1..N")
    ap.add_argument("--step", type=int, default=5, help="counts per key press")
    ap.add_argument("--speed", type=int, default=400, help="steps/s (max ~3400)")
    ap.add_argument("--accel", type=int, default=50,
                    help="acceleration, x100 steps/s^2 (0 = instant)")
    args = ap.parse_args()

    try:
        bus = Bus(args.port, args.baud)
    except OSError as e:
        port = args.port or getattr(e, "filename", None) or "the servo adapter"
        sys.exit(f"Can't open {port}: {e.strerror or e}. "
                 "Is another servo script still running? (Check your other terminal tabs.)")
    share_currents(bus, load_config(), "teleop.py")   # for tools/current_graph.py elsewhere
    try:
        ids = bus.scan(args.max_id)
        if not ids:
            sys.exit("No servos found. Check power supply, wiring and baud rate.")
        curses.wrapper(ui, bus, ids,
                       max(STEP_MIN, min(args.step, STEP_MAX)),
                       max(SPEED_MIN, min(args.speed, SPEED_MAX)),
                       args.accel)
    finally:
        bus.close()


if __name__ == "__main__":
    main()
