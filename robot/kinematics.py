"""
Forward and inverse kinematics of the SO-101 arm on the LeKiwi.

Geometry: The Robot Studio's so101_new_calib.urdf (SO-ARM100 repository,
Simulation/SO101), the model LeRobot's kinematics examples use. Joint angles use
LeRobot's convention: angle = (count - middle of the joint's calibrated range)
x 360 / 4095. So 0° on every joint is the calibration pose: upper arm up,
forearm pointing forward, wrist straight.

Coordinates (meters here, cm in tools/arm_ik.py):
  origin  on the shoulder's turning axis, at the bottom of the arm's base
  x       toward the robot's front (pan.forward in config.json)
  y       to the robot's left
  z       up
The "tip" is the point between the gripper's fingertips (URDF gripper_frame_link).

The arm has 5 joints plus the gripper, so it can't take every orientation. IK takes
the tip position, the gripper's pitch (0 = level, -90 = pointing straight down,
+90 = straight up) and the wrist roll. Which way it points left/right always
follows the shoulder pan.

How IK works: seen from the side, the shoulder lift, elbow and wrist are a chain
of 3 links with parallel axes, so a 2-link triangle gives the exact elbow-up and
elbow-down answers for an idealized arm. Those are starting points for a damped
least-squares solver on the full URDF model, which keeps every joint inside its
limits. The solution closest to the arm's current pose wins.

    arm = ArmModel.from_config(cfg)
    pose = arm.fk([0, 0, 0, 0, 0])                          # joint angles, degrees, IDs 1-5
    angles = arm.ik((0.20, 0.0, 0.10), pitch=-45, roll=0, seed=pose.angles)
    path = arm.plan_line(pose.angles, (0.25, 0.05, 0.10), pitch=-45, roll=0, steps=50)
"""
import math
from collections import namedtuple

import numpy as np

JOINT_IDS = [1, 2, 3, 4, 5]          # shoulder pan, shoulder lift, elbow flex, wrist flex, wrist roll
JOINT_LABELS = ["pan", "lift", "elbow", "wrist", "roll"]
COUNTS_PER_DEG = 4095 / 360.0        # LeRobot's convention

# so101_new_calib.urdf: origin (xyz m, rpy rad) of each joint in its parent link; every axis is z
_URDF_JOINTS = [
    ((0.0388353, -8.97657e-09, 0.0624), (3.14159, 4.18253e-17, -3.14159)),           # shoulder_pan
    ((-0.0303992, -0.0182778, -0.0542), (-1.5708, -1.5708, 0.0)),                    # shoulder_lift
    ((-0.11257, -0.028, 1.73763e-16), (-3.63608e-16, 8.74301e-16, 1.5708)),          # elbow_flex
    ((-0.1349, 0.0052, 3.62355e-17), (4.02456e-15, 8.67362e-16, -1.5708)),           # wrist_flex
    ((5.55112e-17, -0.0611, 0.0181), (1.5708, 0.0486795, 3.14159)),                  # wrist_roll
]
_URDF_TOOL = ((-0.0079, -0.000218121, -0.0981274), (0.0, 3.14159, 0.0))             # gripper_frame_link
_URDF_LIMITS = [(-1.91986, 1.91986), (-1.74533, 1.74533), (-1.69, 1.69),
                (-1.65806, 1.65806), (-2.74385, 2.84121)]                            # rad
_PAN_AXIS = np.array([0.0388353, 0.0, 0.0])    # where the pan axis meets the base (URDF frame)

POS_TOL = 0.0005         # m: IK accepts a solution this close
PITCH_TOL = 0.5          # deg
PITCH_WEIGHT = 0.05      # m per rad: how much a pitch error counts against a position error

Pose = namedtuple("Pose", "angles tip pitch roll wrist elbow")


class Unreachable(ValueError):
    """No joint angles inside the limits put the tip there."""


def _rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _transform(xyz, rpy):
    m = np.eye(4)
    m[:3, :3] = _rpy(*rpy)
    m[:3, 3] = xyz
    return m


_ORIGINS = [_transform(*j) for j in _URDF_JOINTS]
_TOOL = _transform(*_URDF_TOOL)
_UP = np.array([0.0, 0.0, 1.0])


def _rot_z(q):
    c, s = math.cos(q), math.sin(q)
    m = np.eye(4)
    m[0, 0], m[0, 1], m[1, 0], m[1, 1] = c, -s, s, c
    return m


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _angle(v):
    return math.atan2(v[1], v[0])


def smoothstep(t):
    """0 → 1 with zero speed at both ends (gentle start and stop)."""
    return t * t * (3 - 2 * t)


class ArmModel:
    def __init__(self, ranges, front_pan_count, margin=3.0):
        """ranges: {servo ID: (min count, max count)} from the calibration, joints 1-5.
        front_pan_count: pan position that faces the robot's front.
        Joint limits: the calibrated range (where the joint really went), or the URDF
        limits for joints calibrated as a full turn; minus `margin` degrees."""
        self.mid = [(ranges[sid][0] + ranges[sid][1]) / 2.0 for sid in JOINT_IDS]
        lo, hi = [], []
        for i, sid in enumerate(JOINT_IDS):
            low, high = ranges[sid]
            if high - low >= 4000:                       # full turn: use the URDF limits
                a, b = _URDF_LIMITS[i]
            else:
                a, b = (math.radians(self.count_to_deg(i, c)) for c in (low, high))
            lo.append(a + math.radians(margin))
            hi.append(b - math.radians(margin))
        self.lo, self.hi = np.array(lo), np.array(hi)    # rad

        # Robot frame: turn the URDF frame so that x points where pan.forward points
        front = np.zeros(5)
        front[0] = math.radians(self.count_to_deg(0, front_pan_count))
        self._yaw = _angle(self._chain(front)[0][:3, 3] - _PAN_AXIS)
        c, s = math.cos(-self._yaw), math.sin(-self._yaw)
        self._to_robot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])

        # Which way the pan turns the arm (seen from above), and where it points at pan 0
        az = [_angle(self._chain(np.array([p, 0, 0, 0, 0]))[0][:3, 3] - _PAN_AXIS) for p in (0, 0.1)]
        self._az0, self._pan_dir = az[0], math.copysign(1.0, _wrap(az[1] - az[0]))

        # Sign that makes the arm's forward direction point toward the tip at the zero pose
        self._plane_sign = 1.0
        T, frames = self._chain(np.zeros(5))
        self._plane_sign = math.copysign(1.0, float(self._forward_dir(frames) @ T[:3, 2]))

        # Side view at pan 0 (forward, up): shoulder point, link lengths and directions,
        # and which way each joint turns the links after it (+1 or -1)
        s0, links0 = self._side(np.zeros(5))
        self._shoulder = s0
        self._len = [float(np.linalg.norm(u)) for u in links0]
        self._dir0 = [_angle(u) for u in links0]
        self._turn = []
        for j, link in ((1, 0), (2, 1), (3, 2)):
            q = np.zeros(5)
            q[j] = 0.01
            self._turn.append(math.copysign(1.0, _wrap(_angle(self._side(q)[1][link]) - self._dir0[link])))

    @classmethod
    def from_config(cls, cfg):
        m = cfg["arm_model"]
        ranges = {int(sid): tuple(r) for sid, r in m["ranges"].items()}
        return cls(ranges, cfg["pan"]["forward"], m["margin"])

    # ---- counts <-> angles --------------------------------------------------
    def count_to_deg(self, i, count):
        return (count - self.mid[i]) / COUNTS_PER_DEG

    def deg_to_count(self, i, deg):
        return int(round(self.mid[i] + deg * COUNTS_PER_DEG))

    def angles_from_counts(self, counts):
        return [self.count_to_deg(i, c) for i, c in enumerate(counts)]

    def counts_from_angles(self, angles):
        return [self.deg_to_count(i, a) for i, a in enumerate(angles)]

    def limits_deg(self):
        return [(math.degrees(lo), math.degrees(hi)) for lo, hi in zip(self.lo, self.hi)]

    def _limits(self, allow=None):
        """Joint limits (rad), widened to include the angles in `allow` (so a pose
        slightly outside, like the folded rest pose, can still move back inside)."""
        if allow is None:
            return self.lo, self.hi
        a = np.radians(allow)
        return np.minimum(self.lo, a), np.maximum(self.hi, a)

    def within_limits(self, angles, allow=None):
        lo, hi = self._limits(allow)
        q = np.radians(angles)
        return bool(np.all(q >= lo - 1e-6) and np.all(q <= hi + 1e-6))

    # ---- forward kinematics -------------------------------------------------
    def _chain(self, q):
        """q: 5 joint angles (rad). Returns (tool transform, [joint frames]) in the URDF frame."""
        m, frames = np.eye(4), []
        for origin, qi in zip(_ORIGINS, q):
            m = m @ origin @ _rot_z(qi)
            frames.append(m)
        return m @ _TOOL, frames

    def _side(self, q):
        """Side view of the arm (pan 0 only): shoulder point and the vectors
        shoulder→elbow, elbow→wrist, wrist→tip as (forward, up)."""
        T, f = self._chain(q)
        pts = [np.array([p[0], p[2]]) for p in
               (m[:3, 3] - _PAN_AXIS for m in (f[1], f[2], f[3], T))]
        return pts[0], [pts[1] - pts[0], pts[2] - pts[1], pts[3] - pts[2]]

    def _forward_dir(self, frames):
        """Horizontal unit vector the arm reaches toward (perpendicular to the lift axis)."""
        ax, ay = frames[1][0, 2], frames[1][1, 2]       # lift axis x up = (ay, -ax, 0)
        n = math.hypot(ax, ay) * self._plane_sign
        return np.array([ay / n, -ax / n, 0.0])

    def _pitch(self, T, frames):
        a = T[:3, 2]                                    # the gripper points along its tool z
        return math.atan2(float(a @ _UP), float(a @ self._forward_dir(frames)))

    def _robot(self, p):
        return self._to_robot @ (p - _PAN_AXIS)

    def _urdf(self, p):
        return self._to_robot.T @ np.asarray(p, dtype=float) + _PAN_AXIS

    def fk(self, angles):
        """Joint angles (deg, joints 1-5) → Pose: tip / wrist / elbow positions (m, robot
        frame), pitch (deg) and roll (deg)."""
        q = np.radians(angles)
        T, frames = self._chain(q)
        return Pose(list(angles), self._robot(T[:3, 3]), math.degrees(self._pitch(T, frames)),
                    float(angles[4]), self._robot(frames[3][:3, 3]), self._robot(frames[2][:3, 3]))

    # ---- inverse kinematics -------------------------------------------------
    def _guesses(self, target, pitches):
        """Starting points from the side-view triangle: for each pitch, elbow up and down."""
        v = target - _PAN_AXIS
        (a1, a2, a3), (d1, d2, d3), (t1, t2, t3) = self._len, self._dir0, self._turn
        out = []
        facing = _wrap(_angle(v) - self._az0) * self._pan_dir
        for pan, side in ((facing, 1.0), (_wrap(facing + math.pi), -1.0)):
            if self.lo[0] <= pan <= self.hi[0]:      # facing the tip, or turned away from it
                out += self._triangle(pan, np.array([side * math.hypot(v[0], v[1]), v[2]]), pitches)
        return out

    def _triangle(self, pan, reach, pitches):
        (a1, a2, a3), (d1, d2, d3), (t1, t2, t3) = self._len, self._dir0, self._turn
        out = []
        for phi in pitches:
            wrist = reach - a3 * np.array([math.cos(d3 + phi), math.sin(d3 + phi)])
            d = wrist - self._shoulder
            c = (d @ d - a1 * a1 - a2 * a2) / (2 * a1 * a2)     # law of cosines
            bend = math.acos(max(-1.0, min(1.0, c)))             # forearm vs upper arm
            for b in (bend, -bend):                              # elbow one way or the other
                u1 = _angle(d) - math.atan2(a2 * math.sin(b), a1 + a2 * math.cos(b))
                lift = _wrap(u1 - d1) * t1                       # upper arm direction
                elbow = _wrap(u1 + b - d2 - t1 * lift) * t2      # forearm direction
                flex = _wrap(phi - t1 * lift - t2 * elbow) * t3  # gripper pitch
                out.append(np.array([pan, lift, elbow, flex]))
        return out

    def _residual(self, q4, roll, target, pitch, weight):
        T, frames = self._chain(np.append(q4, roll))
        r = T[:3, 3] - target
        if pitch is None:
            return r
        return np.append(r, weight * _wrap(self._pitch(T, frames) - pitch))

    @staticmethod
    def _close_enough(r, weight, strict):
        if np.linalg.norm(r[:3]) > POS_TOL:
            return False
        return len(r) == 3 or not strict or abs(r[3] / weight) <= math.radians(PITCH_TOL)

    def _solve(self, q4, roll, target, pitch, lo, hi, iterations, weight=PITCH_WEIGHT):
        """Damped least squares (Levenberg-Marquardt) from q4, kept inside lo..hi.
        weight: how much a pitch error counts (m per rad) against a position error."""
        q = np.clip(q4, lo, hi)
        r = self._residual(q, roll, target, pitch, weight)
        err, damping = r @ r, 1e-3
        for _ in range(iterations):
            if self._close_enough(r, weight, True):
                break
            J = np.empty((len(r), 4))
            for j in range(4):                          # numerical Jacobian
                dq = np.zeros(4)
                dq[j] = 1e-6
                J[:, j] = (self._residual(q + dq, roll, target, pitch, weight) - r) / 1e-6
            step = np.linalg.solve(J.T @ J + damping * np.eye(4), -J.T @ r)
            blocked = ((q <= lo + 1e-9) & (step < 0)) | ((q >= hi - 1e-9) & (step > 0))
            if blocked.any():                           # a joint against its limit stays put,
                J[:, blocked] = 0.0                     # and the others do the work
                step = np.linalg.solve(J.T @ J + damping * np.eye(4), -J.T @ r)
                step[blocked] = 0.0
            q_new = np.clip(q + step, lo, hi)
            r_new = self._residual(q_new, roll, target, pitch, weight)
            if r_new @ r_new < err:
                q, r, err = q_new, r_new, r_new @ r_new
                damping = max(damping / 3, 1e-9)
            else:
                damping *= 5
                if damping > 1e3:
                    break
        return q, r

    def ik(self, tip, pitch=None, roll=0.0, seed=None, only_seed=False, allow=None, soft=None):
        """Joint angles (deg, joints 1-5) that put the tip at `tip` (m, robot frame) with the
        gripper at `pitch` deg (None = any pitch) and the wrist at `roll` deg.
        Returns the solution closest to `seed` (the current angles). only_seed: just refine
        the seed (small steps along a path). allow: angles that count as inside the limits.
        soft: 0..1, the pitch is only a preference of this strength (the position must still
        be exact); None = the pitch must be met.
        Raises Unreachable if nothing gets within 0.5 mm / 0.5°."""
        lo, hi = self._limits(allow)
        roll_rad = math.radians(roll)
        if not lo[4] - 1e-6 <= roll_rad <= hi[4] + 1e-6:
            a, b = self.limits_deg()[4]
            raise Unreachable(f"roll {roll:.0f}° is outside the wrist roll's {a:.0f}..{b:.0f}°")
        target = self._urdf(tip)
        pitch_rad = None if pitch is None else math.radians(pitch)
        seed_q = None if seed is None else np.radians(seed[:4])
        if only_seed:
            rounds = [[seed_q]]
        else:
            if pitch_rad is not None:
                tries = [pitch_rad]
            else:
                now = [] if seed is None else [math.radians(self.fk(seed).pitch)]
                tries = now + [math.radians(p) for p in (0, -45, 45, -90)]
            # the triangle guesses first; the current pose only if none of them works
            guesses = self._guesses(target, tries)
            slack = math.radians(10)       # a guess far outside the limits won't converge
            inside = [g for g in guesses
                      if np.all(g >= self.lo[:4] - slack) and np.all(g <= self.hi[:4] + slack)]
            rounds = [inside or guesses, [] if seed_q is None else [seed_q]]
        best, best_cost, closest = None, None, None
        for starts in rounds:
            for start in starts:
                weight = PITCH_WEIGHT * (1.0 if soft is None else soft)
                q, r = self._solve(start, roll_rad, target, pitch_rad, lo[:4], hi[:4], 60, weight)
                miss = float(np.linalg.norm(r[:3]))
                closest = miss if closest is None else min(closest, miss)
                if not self._close_enough(r, weight, soft is None):
                    continue
                cost = 0.0 if seed_q is None else float(np.sum(_wrap(q - seed_q) ** 2))
                if best is None or cost < best_cost:
                    best, best_cost = q, cost
            if best is not None:
                break
        if best is None:
            what = "there" if pitch is None else f"there with pitch {pitch:.0f}°"
            raise Unreachable(f"can't reach {what} (closest: {closest * 100:.1f} cm away)")
        return [math.degrees(v) for v in best] + [float(roll)]

    # ---- paths --------------------------------------------------------------
    def plan_line(self, start_angles, tip, pitch, roll, steps, max_joint_step=6.0):
        """Straight-line tip move (see _line). First with the pitch turning evenly; if a
        joint limit is in the way, again with the pitch free to tilt on the way."""
        try:
            return self._line(start_angles, tip, pitch, roll, steps, max_joint_step, False)
        except Unreachable:
            return self._line(start_angles, tip, pitch, roll, steps, max_joint_step, True)

    def _line(self, start_angles, tip, pitch, roll, steps, max_joint_step, soft):
        """Joint angles for a straight-line tip move from start_angles to `tip`, with the
        roll turning evenly and the pitch reaching `pitch` at the end (None = the arm may
        choose). On the way, the pitch turns evenly when it can, but may tilt to keep
        joints off their limits; the tip stays on the line.
        `steps` points, spaced to start and stop gently. Raises Unreachable if any point
        can't be reached, or a joint would have to flip around (more than
        max_joint_step degrees between neighbouring points)."""
        start = self.fk(start_angles)
        end_tip = np.asarray(tip, dtype=float)
        end = self.ik(end_tip, pitch, roll, seed=start_angles, allow=start_angles)
        p0 = start.pitch                                # pitch turns evenly from start to end
        dp = math.degrees(_wrap(math.radians(self.fk(end).pitch - p0)))
        path, q = [], list(start_angles)
        for k in range(1, steps + 1):
            s = smoothstep(k / steps)
            if k == steps:
                q_new = end
            else:
                point = start.tip + s * (end_tip - start.tip)
                step_pitch, step_roll = p0 + s * dp, start.roll + s * (roll - start.roll)
                strength = 0.05 + 0.95 * s * s if soft else None   # firmer toward the end
                try:
                    q_new = self.ik(point, step_pitch, step_roll, seed=q, only_seed=True,
                                    allow=start_angles, soft=strength)
                except Unreachable:
                    try:                                # harder spot: search from scratch
                        q_new = self.ik(point, step_pitch, step_roll, seed=q, allow=start_angles,
                                        soft=strength)
                    except Unreachable:
                        raise Unreachable(f"the straight line leaves the arm's reach {s:.0%} of "
                                          "the way there - try a different pitch, or add 'joint' "
                                          "to get there with a joint move")
            jump = max(abs(a - b) for a, b in zip(q_new, q))
            if jump > max_joint_step:
                raise Unreachable(f"the straight line passes a pose where the arm would have "
                                  f"to flip ({jump:.0f}° in one step) - try a different "
                                  f"pitch, or add 'joint' to get there with a joint move")
            path.append(q_new)
            q = q_new
        return path

    def plan_joints(self, start_angles, end_angles, steps):
        """Joint-space move: every joint turns evenly and all arrive together."""
        a, b = np.asarray(start_angles, float), np.asarray(end_angles, float)
        return [list(a + smoothstep(k / steps) * (b - a)) for k in range(1, steps + 1)]
