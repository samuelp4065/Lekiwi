"""
The servo bus, through the ROS 2 driver: an object with the methods of
robot.servo_bus.Bus that the project's tools use, backed by ros/servo_driver.py
instead of the serial port. This is what the tools' --ros option uses, so several
of them can run at once next to the driver.

    bus = RosBus(cfg, "arm_ik")        # waits for the driver (ConnectionError if none)
    bus.read_position(3)               # from the driver's latest /joint_states
    bus.set_position(3, 2500, 300)     # → /arm/command (the driver checks and ramps it)
    bus.take_event()                   # "STOPPED: ..." if the driver stopped the arm
    bus.close()

Differences from the real bus:
  - readings are the driver's latest (30 per second); torque, mode and load come from
    /diagnostics (2 per second)
  - only arm joints and the gripper can be moved; the driver enforces its limits
  - set_torque(sid, True) does nothing (the driver powers a joint when it is first
    commanded, without a jump); going limp is `ros2 service call /arm/hold ...`
"""
import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from robot.servo_bus import ADDR_OPERATING_MODE, ADDR_TORQUE_ENABLE, POS_MAX, POS_MIN
from ros.joint_map import JointMap

STALE = 0.5          # s: a reading older than this counts as "no reply"


class RosBus:
    remote = True

    def __init__(self, cfg, node_name, wait=5.0):
        self.map = JointMap(cfg)
        self.port, self.fd, self.reconnects = "ros", 1, 0
        self.on_close, self.on_reconnect = [], []
        self._lock = threading.Lock()
        self._joints = {}            # sid -> (time, rad, rad/s, A)
        self._diag = {}              # sid -> (time, {key: value})
        self._events = []
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node(node_name)
        self.node.create_subscription(JointState, "joint_states", self._on_joints, 10)
        self.node.create_subscription(DiagnosticArray, "diagnostics", self._on_diag, 10)
        self.node.create_subscription(String, "arm/events", self._on_event, 10)
        self._cmd = self.node.create_publisher(JointState, "arm/command", 50)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, name="ros-bus", daemon=True)
        self._thread.start()
        end = time.monotonic() + wait
        while time.monotonic() < end:
            with self._lock:
                if self._joints and self._diag:
                    return
            time.sleep(0.05)
        self.close()
        raise ConnectionError("no ROS servo driver found - start it first: "
                              "python ros/servo_driver.py (add --sim for a simulated arm)")

    def _spin(self):
        try:
            self._executor.spin()
        except Exception:
            pass

    # ---- incoming -----------------------------------------------------------
    def _on_joints(self, msg):
        now = time.monotonic()
        with self._lock:
            for i, name in enumerate(msg.name):
                sid = self.map.ids.get(name)
                if sid is None:
                    continue
                pick = lambda arr: arr[i] if i < len(arr) else 0.0
                self._joints[sid] = (now, pick(msg.position), pick(msg.velocity), pick(msg.effort))

    def _on_diag(self, msg):
        now = time.monotonic()
        with self._lock:
            for st in msg.status:
                parts = st.name.split()
                if len(parts) >= 2 and parts[0] == "servo" and parts[1].isdigit():
                    self._diag[int(parts[1])] = (now, {kv.key: kv.value for kv in st.values})

    def _on_event(self, msg):
        with self._lock:
            self._events.append(msg.data)

    def _joint(self, sid):
        with self._lock:
            j = self._joints.get(sid)
        return j if j and time.monotonic() - j[0] < STALE else None

    def _diag_values(self, sid):
        with self._lock:
            d = self._diag.get(sid)
        return d[1] if d and time.monotonic() - d[0] < 3 * STALE + 1.0 else None

    # ---- the Bus methods ----------------------------------------------------
    def ping(self, sid):
        return self._joint(sid) is not None

    def scan(self, max_id=20):
        return [sid for sid in self.map.all_ids if sid <= max_id and self.ping(sid)]

    def read_position(self, sid):
        j = self._joint(sid)
        return None if j is None else self.map.to_count(sid, j[1])

    def read_state(self, sid):
        """(position, speed, load); the load is from /diagnostics (up to 0.5 s old)."""
        j = self._joint(sid)
        if j is None:
            return None
        d = self._diag_values(sid) or {}
        try:
            load = int(round(float(d.get("load_percent", 0.0)) * 10))
        except ValueError:
            load = 0
        return self.map.to_count(sid, j[1]), int(round(self.map.speed_to_steps(sid, j[2]))), load

    def read_current(self, sid):
        j = self._joint(sid)
        return None if j is None else j[3] * 1000.0

    def read_byte(self, sid, addr):
        d = self._diag_values(sid)
        if d is None:
            return None
        if addr == ADDR_TORQUE_ENABLE:
            return {"yes": 1, "no (limp)": 0}.get(d.get("holding"))
        if addr == ADDR_OPERATING_MODE:
            return {"position": 0, "wheel": 1}.get(d.get("mode"))
        raise ValueError(f"register {addr} isn't available through the ROS driver")

    def set_position(self, sid, pos, speed=1000, accel=50):
        if sid not in self.map.arm_ids:
            raise ValueError(f"ID {sid} is not an arm joint - the ROS driver only moves the arm")
        pos = max(POS_MIN, min(POS_MAX, int(pos)))
        msg = JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = [self.map.names[sid]]
        msg.position = [float(self.map.to_rad(sid, pos))]
        msg.velocity = [float(self.map.speed_to_rad(sid, max(1, speed)))]
        self._cmd.publish(msg)
        return pos

    def set_torque(self, sid, on):
        if not on:
            raise ValueError("going limp through ROS: ros2 service call /arm/hold "
                             "std_srvs/srv/SetBool \"{data: false}\" (support the arm first)")

    def set_wheel_speed(self, sid, speed):
        raise ValueError("the ROS driver doesn't drive the wheels")

    def take_event(self):
        """The newest "STOPPED: ..." message from the driver since the last call, or None."""
        with self._lock:
            events, self._events = self._events, []
        return events[-1] if events else None

    def close(self):
        callbacks, self.on_close = self.on_close, []
        for callback in callbacks:
            try:
                callback()
            except Exception:
                pass
        if self.fd is None:
            return
        self.fd = None
        self._executor.shutdown(timeout_sec=1.0)
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
