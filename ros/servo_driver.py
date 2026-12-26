#!/usr/bin/env python3
"""
ROS 2 driver for the LeKiwi's servos. It is the only program that opens the servo
bus: it publishes every motor's state and moves the arm when asked, so any number
of other programs (the current graph, arm_ik.py, RViz on a laptop) can run at once.

    conda activate ros_env
    python ros/servo_driver.py             # the real robot
    python ros/servo_driver.py --sim       # a simulated arm, no hardware needed
    ros2 launch ros/robot.launch.py        # this driver + the 3D model (robot_state_publisher)

Publishes
  /joint_states   sensor_msgs/JointState     every motor (arm joints, gripper, wheels):
                                             position (rad), velocity (rad/s),
                                             effort = motor current (A)        30 times/s
  /diagnostics    diagnostic_msgs/DiagnosticArray   per motor: holding or limp, mode,
                                             load (%), current, voltage, temperature   2/s
  /arm/events     std_msgs/String            "STOPPED: ..." whenever the driver stops the arm
Listens to
  /arm/command    sensor_msgs/JointState     name + position (rad) for arm joints and the
                                             gripper; velocity (rad/s, optional) = speed limit
Services
  /arm/stop       std_srvs/Trigger           stop where it is
  /arm/hold       std_srvs/SetBool           true: hold the present pose; false: go limp
                                             (support the arm first: it drops)

Safety, all inside the driver so no client can skip it:
  - the wheels are only read, never commanded (use the follower for those)
  - targets are clamped to the joint limits (a joint outside them may only move back in)
  - every joint moves at most ros.max_joint_speed (90°/s), ramping toward its target
  - a joint is powered with its goal at its present position first, so it can't jump
  - load over collision.max_load (60 %) on any arm joint (not the gripper, which may
    squeeze) for collision.confirm readings in a row: the arm stops where it is, an
    event is published, and commands are ignored for ros.stop_pause seconds
  - an arm joint that stops answering while moving also stops the arm
On exit the arm keeps holding its pose, as with the other tools.
"""
import argparse
import math
import os
import sys
import time

if not __package__:   # started as a file: make the project importable
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from config import load_config
from robot.servo_bus import ADDR_OPERATING_MODE, ADDR_TORQUE_ENABLE, SPEED_MAX, Bus
from ros.joint_map import JointMap

POSITION_MODE, WHEEL_MODE = 0, 1
STOP_ACCEL = 100            # x100 steps/s^2: a quick but not violent stop
MAX_MISSED = 3              # readings in a row without a reply → that joint counts as gone
LOAD_CHECKED = (1, 2, 3, 4, 5)   # not the gripper: holding an object is a high load


class ServoDriver(Node):
    def __init__(self, bus, cfg, sim=False):
        super().__init__("servo_driver")
        self.bus, self.cfg, self.sim = bus, cfg, sim
        self.map = JointMap(cfg)
        r = cfg["ros"]
        self.rate = r["rate"]
        self.max_speed = {sid: self.map.speed_to_steps(sid, math.radians(r["max_joint_speed"]))
                          for sid in self.map.arm_ids}
        self.stop_pause = r["stop_pause"]
        self.max_load, self.confirm = cfg["collision"]["max_load"], cfg["collision"]["confirm"]

        self.tele = {}                                   # sid -> latest telemetry dict
        self.missed = {sid: 0 for sid in self.map.all_ids}
        self.torque, self.mode = {}, {}
        for sid in self.map.all_ids:
            self.mode[sid] = bus.read_byte(sid, ADDR_OPERATING_MODE)
            torque = bus.read_byte(sid, ADDR_TORQUE_ENABLE)
            self.torque[sid] = None if torque is None else torque == 1
        missing = [self.map.names[s] for s in self.map.all_ids if self.mode[s] is None]
        if missing:
            self.get_logger().warning(f"no answer from: {', '.join(missing)}")
        for sid in self.map.arm_ids:
            if self.mode[sid] not in (None, POSITION_MODE):
                self.get_logger().warning(f"{self.map.names[sid]} is in mode {self.mode[sid]}, "
                                          "not position mode: it will never be moved")
        self.target, self.speed, self.sent = {}, {}, {}  # counts, steps/s, counts (float)
        self.over = {sid: 0 for sid in LOAD_CHECKED}
        self.blocked_until = 0.0
        self._rr = 0                                     # round robin for mode / torque reads

        self.pub_joints = self.create_publisher(JointState, "joint_states", 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, "diagnostics", 10)
        self.pub_events = self.create_publisher(String, "arm/events", 10)
        self.create_subscription(JointState, "arm/command", self.on_command, 50)
        self.create_service(Trigger, "arm/stop", self.on_stop)
        self.create_service(SetBool, "arm/hold", self.on_hold)
        self.create_timer(1.0 / self.rate, self.tick)
        self.create_timer(1.0 / r["diagnostics_rate"], self.publish_diagnostics)
        self.get_logger().info(
            f"servo driver running on {'a SIMULATED arm' if sim else bus.port}, {self.rate:g} "
            f"readings/s. Arm joints: {', '.join(self.map.names[s] for s in self.map.arm_ids)}")

    # ---- commands -----------------------------------------------------------
    def present(self, sid):
        t = self.tele.get(sid)
        return t["pos"] if t else self.bus.read_position(sid)

    def power_on_here(self, sid):
        """Hold the joint where it is: goal = present position first, then power on."""
        pos = self.present(sid)
        if pos is None:
            return None
        self.bus.set_position(sid, pos, 400, STOP_ACCEL)
        self.bus.set_torque(sid, True)
        self.torque[sid] = True
        self.sent[sid] = float(pos)
        return pos

    def on_command(self, msg):
        if time.monotonic() < self.blocked_until:
            return
        for i, name in enumerate(msg.name):
            sid = self.map.ids.get(name)
            if sid not in self.map.arm_ids:
                self.get_logger().warning(f"/arm/command: '{name}' is not an arm joint - ignored",
                                          throttle_duration_sec=5.0)
                continue
            if self.mode.get(sid) != POSITION_MODE or i >= len(msg.position):
                continue
            here = self.present(sid)
            if here is None:
                continue
            lo, hi = self.map.limits_counts(sid)
            lo, hi = min(lo, here), max(hi, here)        # outside the limits: only back in
            goal = max(lo, min(hi, self.map.to_count(sid, msg.position[i])))
            speed = self.max_speed[sid]
            if i < len(msg.velocity) and msg.velocity[i] > 0:
                speed = min(speed, self.map.speed_to_steps(sid, msg.velocity[i]))
            if not self.torque.get(sid):
                if self.power_on_here(sid) is None:
                    continue
            self.sent.setdefault(sid, float(here))
            self.target[sid], self.speed[sid] = goal, max(1.0, speed)

    def stop_arm(self, reason, pause=0.0):
        """Stop every powered arm joint where it is."""
        for sid in self.map.arm_ids:
            if self.torque.get(sid):
                pos = self.present(sid)
                if pos is not None:
                    self.bus.set_position(sid, pos, SPEED_MAX, STOP_ACCEL)
                    self.sent[sid] = float(pos)
        self.target.clear()
        self.blocked_until = time.monotonic() + pause
        self.pub_events.publish(String(data=f"STOPPED: {reason}"))
        self.get_logger().warning(f"arm stopped: {reason}")

    def on_stop(self, request, response):
        self.stop_arm("stop requested")
        response.success, response.message = True, "arm stopped where it is"
        return response

    def on_hold(self, request, response):
        self.target.clear()
        if request.data:
            held = [self.map.names[s] for s in self.map.arm_ids
                    if self.mode.get(s) == POSITION_MODE and self.power_on_here(s) is not None]
            response.message = "holding: " + ", ".join(held)
        else:
            for sid in self.map.arm_ids:
                self.bus.set_torque(sid, False)
                self.torque[sid] = False
                self.sent.pop(sid, None)
            response.message = "arm limp (holding power off)"
        response.success = True
        self.get_logger().info(response.message)
        return response

    # ---- the loop -----------------------------------------------------------
    def tick(self):
        try:
            self._tick()
        except ConnectionError as e:
            self.get_logger().fatal(f"{e} - stopping the driver")
            raise SystemExit(1)

    def _tick(self):
        for sid in self.map.all_ids:
            t = self.bus.read_telemetry(sid)
            if t is None:
                self.missed[sid] += 1
                if sid in self.target and self.missed[sid] >= MAX_MISSED:
                    self.stop_arm(f"{self.map.names[sid]} stopped answering", self.stop_pause)
                continue
            self.missed[sid] = 0
            self.tele[sid] = t
        sid = self.map.all_ids[self._rr % len(self.map.all_ids)]    # one motor per reading
        self._rr += 1
        torque = self.bus.read_byte(sid, ADDR_TORQUE_ENABLE)
        if torque is not None:
            self.torque[sid] = torque == 1
        mode = self.bus.read_byte(sid, ADDR_OPERATING_MODE)
        if mode is not None:
            self.mode[sid] = mode

        # move toward the targets, each joint at its speed
        for sid in list(self.target):
            goal, sent = self.target[sid], self.sent[sid]
            step = self.speed[sid] / self.rate
            new = sent + max(-step, min(step, goal - sent))
            if int(round(new)) != int(round(sent)) or abs(goal - new) < 1e-6:
                self.bus.set_position(sid, int(round(new)),
                                      max(20, int(self.speed[sid] * 1.3)), 0)
            self.sent[sid] = new
            if abs(goal - new) < 1e-6:
                del self.target[sid]

        # load limit
        for sid in LOAD_CHECKED:
            t = self.tele.get(sid)
            if not (t and self.torque.get(sid)):
                self.over[sid] = 0
                continue
            load = t["load"] / 10.0
            self.over[sid] = self.over[sid] + 1 if abs(load) > self.max_load else 0
            if self.over[sid] >= self.confirm:
                self.over = {s: 0 for s in LOAD_CHECKED}
                self.stop_arm(f"{self.map.names[sid]} load {load:+.0f} % is over the "
                              f"{self.max_load:.0f} % limit - something in the way?",
                              self.stop_pause)
                break

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        for sid in self.map.all_ids:
            t = self.tele.get(sid)
            if t is None:
                continue
            msg.name.append(self.map.names[sid])
            msg.position.append(self.map.to_rad(sid, t["pos"]))
            msg.velocity.append(self.map.speed_to_rad(sid, t["speed"]))
            msg.effort.append(t["current"] / 1000.0)
        self.pub_joints.publish(msg)

    def publish_diagnostics(self):
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        for sid in self.map.all_ids:
            st = DiagnosticStatus(name=f"servo {sid} {self.map.names[sid]}",
                                  hardware_id=f"sts3215 id {sid}")
            t = self.tele.get(sid)
            if t is None or self.missed[sid] >= MAX_MISSED:
                st.level, st.message = DiagnosticStatus.ERROR, "no reply"
            else:
                hot = t["temperature"] >= 60
                st.level = DiagnosticStatus.WARN if hot else DiagnosticStatus.OK
                st.message = "hot" if hot else "ok"
                torque, mode = self.torque.get(sid), self.mode.get(sid)
                st.values = [
                    KeyValue(key="holding", value="unknown" if torque is None else
                             "yes" if torque else "no (limp)"),
                    KeyValue(key="mode", value={POSITION_MODE: "position", WHEEL_MODE: "wheel"}
                             .get(mode, str(mode))),
                    KeyValue(key="position", value=str(t["pos"])),
                    KeyValue(key="load_percent", value=f"{t['load'] / 10:.1f}"),
                    KeyValue(key="current_ma", value=f"{t['current']:.0f}"),
                    KeyValue(key="voltage", value=f"{t['voltage']:.1f}"),
                    KeyValue(key="temperature_c", value=str(t["temperature"])),
                ]
            arr.status.append(st)
        self.pub_diag.publish(arr)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="simulated arm instead of the robot")
    args, ros_args = ap.parse_known_args()
    cfg = load_config()
    if args.sim:
        from robot.sim_bus import SimBus
        bus = SimBus()
    else:
        try:
            bus = Bus()
        except OSError as e:
            sys.exit(f"servo port unavailable ({e}) - is another servo program running?")
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = None
    try:
        node = ServoDriver(bus, cfg, sim=args.sim)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except SystemExit as e:
        return e.code
    finally:
        if node:
            node.destroy_node()
        bus.close()                      # joints that were holding keep holding
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
