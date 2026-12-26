#!/usr/bin/env python3
"""
Live graph of every motor's current in the terminal. When the robot bumps into
something, the motor that pushes against it draws more current: its row jumps
up and turns red.

Two terminals (the usual way): start this in one, and the program that moves the
robot in the other, in either order. That program shares its readings with this
graph (only one program can use the servo bus, so this one doesn't open it):

    python tools/current_graph.py              # terminal 1: the graph, waits for a program
    python tools/arm_ik.py                     # terminal 2: or teleop.py, arm_follow.py,
                                               #   collision_sweep.py

On its own (no other servo program running):

    python tools/current_graph.py --direct     # reads the servos itself
    python tools/current_graph.py --hold       # same, and the arm joints hold their pose
                                               #   first, so pushing the arm shows up

With the ROS 2 driver (ros/servo_driver.py) running, in the ros_env conda environment:

    python tools/current_graph.py --ros        # add --hold to make the arm hold its pose

Testing current against real bumps: press space (or Enter) right after each real
bump. When you quit, it reports which bumps turned red, which red flags came with no
bump, and whether some jump threshold separates the two. --log saves every reading.

A limp joint (holding power off) draws no current, so its row stays flat.
Settings: "graph" in config.json.
"""
import argparse
import os
import select
import sys
import termios
import time
import tty

if not __package__:   # started as a file (e.g. python tools/teleop.py): make the project importable
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config import ARM_IDS, WHEEL_IDS, load_config
from robot.collision import hold_here
from robot.current_graph import graph_from_config
from robot.servo_bus import Bus


LOGS_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs")


def start(graph, args):
    """Start the graph, with the bump key and the log if asked for."""
    graph.marking = sys.stdin.isatty()
    if args.log:
        path = args.log
        if path == "auto":
            os.makedirs(LOGS_DIR, exist_ok=True)
            path = os.path.join(LOGS_DIR, f"current-{time.strftime('%Y%m%d-%H%M%S')}.csv")
        graph.start_log(path)
    graph.start()


def run_until(graph, end):
    """Show the graph until Ctrl+C (or `end`). Space or Enter marks a real bump."""
    fd = sys.stdin.fileno() if sys.stdin.isatty() else None
    saved = termios.tcgetattr(fd) if fd is not None else None
    try:
        if fd is not None:
            tty.setcbreak(fd)                    # keys arrive at once and aren't echoed
        while end is None or time.monotonic() < end:
            if fd is None:
                time.sleep(0.2)
                continue
            if select.select([fd], [], [], 0.1)[0]:
                key = os.read(fd, 1)
                if key in (b" ", b"\n", b"\r"):
                    graph.mark()
    except KeyboardInterrupt:
        pass
    finally:
        if saved is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, saved)


def listen(cfg, args):
    """Show the currents another program shares; never opens the servo bus."""
    graph = graph_from_config(None, cfg, listen=True, ids=args.ids, jump=args.jump,
                              seconds=args.seconds, scale=args.scale)
    start(graph, args)
    try:
        run_until(graph, time.monotonic() + args.duration if args.duration else None)
    finally:
        graph.stop()
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--direct", action="store_true",
                    help="read the servos itself (only when no other servo program runs)")
    ap.add_argument("--hold", action="store_true",
                    help="like --direct, and the arm joints hold their present pose "
                         "(no motion), so bumps show up")
    ap.add_argument("--ros", action="store_true",
                    help="show the motors of the ROS 2 driver (ros/servo_driver.py); "
                         "run in the ros_env conda environment")
    ap.add_argument("--ids", type=int, nargs="+", metavar="ID", help="servo IDs to show (default graph.ids)")
    ap.add_argument("--jump", type=float, help="mA above the recent level that turns a row red")
    ap.add_argument("--seconds", type=float, help="history shown")
    ap.add_argument("--scale", type=float, help="mA at full bar height")
    ap.add_argument("--duration", type=float, help="stop after this many seconds")
    ap.add_argument("--log", nargs="?", const="auto", metavar="FILE",
                    help="save every reading and every marked bump to a CSV file "
                         "(default: logs/current-<date>.csv)")
    args = ap.parse_args()

    cfg = load_config()
    if args.ros:
        try:
            from ros.ros_bus import RosBus
        except ImportError:
            sys.exit("--ros needs ROS 2: conda activate ros_env (then run this again)")
        try:
            bus = RosBus(cfg, "current_graph")
        except ConnectionError as e:
            sys.exit(str(e))
    elif not (args.direct or args.hold):
        return listen(cfg, args)
    else:
        try:
            bus = Bus()
        except OSError as e:
            sys.exit(f"servo port unavailable ({e}) - another servo program is running: "
                     "start this without --direct / --hold to show its motors "
                     "(or with --ros if it's the ROS driver)")
    graph = None
    try:
        graph = graph_from_config(bus, cfg, ids=args.ids, jump=args.jump,
                                  seconds=args.seconds, scale=args.scale)
        bad = [i for i in graph.ids if i not in ARM_IDS | WHEEL_IDS]
        if bad:
            raise ValueError(f"not servo IDs of this robot: {bad}")
        if args.hold:
            arm = [i for i in graph.ids if i in ARM_IDS]
            hold_here(bus, arm)          # goal = present position first: nothing moves
            print("Arm joints are holding their pose.")
        start(graph, args)
        run_until(graph, time.monotonic() + args.duration if args.duration else None)
    except KeyboardInterrupt:
        pass
    except (ValueError, RuntimeError) as e:
        print(f"Error: {e}")
        return 1
    finally:
        if graph:
            graph.stop()                 # before closing the bus
        bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
