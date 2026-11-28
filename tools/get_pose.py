#!/usr/bin/env python3
"""
Read the current pose (encoder value of every servo) once and print it.

    python3 tools/get_pose.py

Use from other code:
    from tools.get_pose import get_pose
    pose = get_pose()          # {1: 1992, 2: 813, ...}
"""
import os
import sys

if not __package__:   # started as a file (e.g. python tools/teleop.py): make the project importable
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from robot.servo_bus import Bus

PORT, BAUD = None, 1000000          # None = find the adapter automatically
SERVO_IDS = range(1, 10)       # IDs 1..9


def get_pose(port=PORT, baud=BAUD, ids=SERVO_IDS):
    """Return {servo_id: encoder_count} (0..4095, None if no reply)."""
    bus = Bus(port, baud)
    try:
        return {i: bus.read_position(i) for i in ids}
    finally:
        bus.close()


if __name__ == "__main__":
    pose = get_pose()
    for sid, count in pose.items():
        print(f"ID {sid}: {count}")
    print(list(pose.values()))
