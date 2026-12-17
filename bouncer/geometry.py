"""Small geometry helpers shared by the controllers, the guard and the backends.

A tool pose, for any tool (Pose): the TCP's position in the Lite 6 base frame (m) and its orientation, a rotation
matrix whose columns are the TCP frame's x, y and z axes in the base frame. The z axis is the tool axis (out of a
paddle's face, along a gripper's fingers).

The guard (bouncer/robot/guard.py) reads five members of whatever pose it is given, so a task can keep its own
pose type: position, tool_axis (the TCP's z axis, unit), heading (a direction for the TCP's x axis: the IK keeps
only its part across the tool axis), with_position(p) and with_tool_axis(n) (the same pose, its tool axis turned
to n). Pose and PaddlePose both have them.

The paddle pose (PaddlePose, the bounce task's) is six numbers in the Lite 6 base frame:

    x, y, z      the face centre, m
    roll, pitch  the face tilt: the face normal is Ry(pitch) Rx(roll) z_hat, so a small positive roll tips the
                 normal toward -y and a small positive pitch tips it toward +x
    yaw          the handle heading: the direction from the clamp to the face centre, from base +x, rad

Its tool axis is the face normal and its heading the handle heading.
"""

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True, eq=False)
class Pose:
    """A TCP pose in the base frame: position (3,), m, and rotation (3, 3), columns the TCP's x, y, z axes. Both are
    stored as read-only float arrays."""
    position: np.ndarray
    rotation: np.ndarray

    def __post_init__(self):
        for name, shape in (("position", (3,)), ("rotation", (3, 3))):
            a = np.array(getattr(self, name), float)
            if a.shape != shape:
                raise ValueError(f"Pose.{name} must have shape {shape}, not {a.shape}")
            a.flags.writeable = False
            object.__setattr__(self, name, a)

    @classmethod
    def from_axes(cls, position, tool_axis, heading):
        """The pose at `position` whose z axis is tool_axis and whose x axis is heading's part across it."""
        z = np.asarray(tool_axis, float) / np.linalg.norm(tool_axis)
        x = np.asarray(heading, float) - np.dot(heading, z) * z
        if np.linalg.norm(x) < 1e-9:
            raise ValueError("Pose.from_axes: the heading is parallel to the tool axis")
        x = x / np.linalg.norm(x)
        return cls(position, np.column_stack([x, np.cross(z, x), z]))

    @property
    def tool_axis(self):
        return self.rotation[:, 2].copy()

    @property
    def heading(self):
        return self.rotation[:, 0].copy()

    def with_position(self, p):
        return Pose(p, self.rotation)

    def with_tool_axis(self, n):
        """The same position, orientation turned by the smallest rotation that takes the tool axis to n."""
        z, n = self.rotation[:, 2], np.asarray(n, float) / np.linalg.norm(n)
        axis = np.cross(z, n)
        s, c = float(np.linalg.norm(axis)), float(np.dot(z, n))
        if s < 1e-12:
            if c > 0:
                return self
            return Pose(self.position, rotation_about(self.rotation[:, 0], math.pi) @ self.rotation)
        return Pose(self.position, rotation_about(axis / s, math.atan2(s, c)) @ self.rotation)

    def as_matrix(self):
        """4x4 homogeneous transform, base frame from TCP frame."""
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = self.rotation, self.position
        return T


@dataclass(frozen=True)
class PaddlePose:
    x: float
    y: float
    z: float
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0

    @property
    def position(self):
        return np.array([self.x, self.y, self.z])

    @property
    def tilt(self):
        """(roll, pitch) as an array."""
        return np.array([self.roll, self.pitch])

    @property
    def normal(self):
        return normal_from_roll_pitch(self.roll, self.pitch)

    @property
    def handle_direction(self):
        """Horizontal unit vector of the handle heading (the IK projects it onto the face plane)."""
        return np.array([math.cos(self.yaw), math.sin(self.yaw), 0.0])

    def as_array(self):
        return np.array([self.x, self.y, self.z, self.roll, self.pitch, self.yaw])

    @classmethod
    def from_array(cls, a):
        return cls(*(float(v) for v in a))

    def with_position(self, p):
        return PaddlePose(float(p[0]), float(p[1]), float(p[2]), self.roll, self.pitch, self.yaw)

    def with_tilt(self, roll, pitch):
        return PaddlePose(self.x, self.y, self.z, float(roll), float(pitch), self.yaw)

    # -- what the guard reads of any pose (module docstring) ----------------------------------------------------------
    @property
    def tool_axis(self):
        return self.normal

    @property
    def heading(self):
        return self.handle_direction

    def with_tool_axis(self, n):
        """n must point up (n_z > 0): roll_pitch_from_normal."""
        return self.with_tilt(*roll_pitch_from_normal(n))

    def to_pose(self):
        """The same pose as a Pose: z axis the face normal, x axis the handle heading across it."""
        return Pose.from_axes(self.position, self.normal, self.handle_direction)


def make_pose(x, y, z, roll, pitch, yaw):
    return PaddlePose(float(x), float(y), float(z), float(roll), float(pitch), float(yaw))


def normal_from_roll_pitch(roll, pitch):
    """Unit face normal Ry(pitch) Rx(roll) z_hat."""
    return np.array([math.cos(roll) * math.sin(pitch), -math.sin(roll), math.cos(roll) * math.cos(pitch)])


def roll_pitch_from_normal(n):
    """Inverse of normal_from_roll_pitch for an upward normal (n_z > 0). -> (roll, pitch)."""
    n = np.asarray(n, float) / np.linalg.norm(n)
    return math.asin(max(-1.0, min(1.0, -n[1]))), math.atan2(n[0], n[2])


def tilt_angle(n):
    """Angle between the normal n and vertical, rad."""
    n = np.asarray(n, float)
    return math.acos(max(-1.0, min(1.0, n[2] / np.linalg.norm(n))))


def clip_norm(v, r):
    """v scaled down to length r if it is longer."""
    v = np.asarray(v, float)
    length = float(np.linalg.norm(v))
    return v if length <= r else v * (r / length)


def move_toward(current, target, max_step):
    """One rate-limited step from current toward target: the whole way if it is within max_step (vector length)."""
    current, target = np.asarray(current, float), np.asarray(target, float)
    return current + clip_norm(target - current, max_step)


def stop_speed(gap, a_max, dt):
    """The fastest speed toward a target `gap` away (>= 0, per component) that can still be braked to a stop on it at
    a_max, in discrete time: the largest v whose run of speeds v, v - a dt, ..., v - n a dt (each held one tick, the
    last no more than a dt) covers exactly the gap. A limiter that never closes faster than this never overshoots."""
    gap = np.asarray(gap, float)
    n = np.floor((np.sqrt(1 + 8 * gap / (a_max * dt * dt)) - 1) / 2)
    return (gap / dt + a_max * dt * n * (n + 1) / 2) / (n + 1)


def smoothstep(x):
    """0 below 0, 1 above 1, 3x^2 - 2x^3 between (zero slope at both ends)."""
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


def clip(x, lo, hi):
    return min(hi, max(lo, x))


def rotation_about(axis, angle):
    """Rotation matrix by `angle` (rad) about a unit axis (Rodrigues)."""
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


def rotvec_to_matrix(rotvec):
    """Rotation matrix of a rotation vector (axis x angle, rad)."""
    rv = np.asarray(rotvec, float)
    angle = float(np.linalg.norm(rv))
    return np.eye(3) if angle < 1e-12 else rotation_about(rv / angle, angle)


def tilt_matrix(roll_pitch_deg):
    """Ry(pitch) Rx(roll) from degrees: the rotation that tips z_hat to normal_from_roll_pitch."""
    roll, pitch = np.radians(roll_pitch_deg)
    Rx = np.array([[1, 0, 0], [0, math.cos(roll), -math.sin(roll)], [0, math.sin(roll), math.cos(roll)]])
    Ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
    return Ry @ Rx
