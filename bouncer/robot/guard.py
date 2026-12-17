"""The safety guard: a tool pose in, a safe joint target out. Every arm backend runs it before it streams anything, so
the simulated arm and the real Lite 6 get exactly the same joint targets for the same poses.

Per tick, in order:
  1. Workspace and orientation limits (GuardLimits, set by the task): a TCP outside the task's box is clamped back
     into it, and a tool axis tipped further than the task allows from its reference direction is turned back to
     the limit; both are flagged.
  2. Inverse kinematics for the TCP position, tool axis and heading, seeded from the last joint target. A pose the
     IK can't reach, or a solution near the wrist singularity (joint 5 near 0), past the reach rule or near a joint
     limit, is rejected: the target becomes "stay where you are" and step 3 brings the arm to a smooth stop.
  3. Joint speed and acceleration clamps on the step from the last target: what our own code promises the arm never
     to ask for, whatever the controllers above it do.

The pose may be a geometry.Pose or any type with the five members the guard reads (bouncer/geometry.py docstring);
the bounce task sends its PaddlePose as it is. The limits are the task's: the bounce task's are a box around the
nominal face point and a tilt from +z (bouncer/bounce/paddle.py guard_limits).

Owns (single writer):  q_cmd, qd_cmd (the last joint target and its rate).
"""

import enum
import math
from dataclasses import dataclass

import numpy as np

from bouncer.config import check_choice
from bouncer.geometry import Pose, stop_speed

JOINT_LIMITERS = ("braking_acc", "braking", "rate")     # GuardConfig.joint_limiter (limit_joint_step)


class GuardFlag(enum.IntFlag):
    """What the guard changed this tick (several can be set). Logged every cycle."""
    OK = 0
    CLAMPED_TO_BOX = 1            # the TCP was outside the workspace box
    CLAMPED_TILT = 2              # the tool axis was tipped past the orientation limit
    IK_FAILED = 4                 # no IK solution: holding position
    NEAR_SINGULARITY = 8          # the solution was too close to a singularity or limit: holding position
    SPEED_CLAMPED = 16            # the joint speed clamp acted
    ACCEL_CLAMPED = 32            # the joint acceleration clamp acted


@dataclass(frozen=True)
class GuardLimits:
    """Where the task lets its tool go (step 1). Every pose is clamped into these before the IK sees it."""
    box_lo: tuple                 # the TCP's workspace box, lower corner, base frame, m
    box_hi: tuple                 # ... upper corner, m
    axis: tuple = (0.0, 0.0, 1.0)   # the reference direction for the tool axis, base frame (made unit): +z for a
                                    # paddle face up, -z for a gripper pointing down
    max_tilt_deg: float = 180.0   # the tool axis stays within this angle of `axis`

    def __post_init__(self):
        lo, hi = np.asarray(self.box_lo, float), np.asarray(self.box_hi, float)
        if lo.shape != (3,) or hi.shape != (3,) or np.any(lo > hi):
            raise ValueError(f"GuardLimits: box_lo {self.box_lo} and box_hi {self.box_hi} are not a box")
        axis = np.asarray(self.axis, float)
        if axis.shape != (3,) or np.linalg.norm(axis) < 1e-9:
            raise ValueError(f"GuardLimits: axis {self.axis} is not a direction")
        object.__setattr__(self, "box_lo", tuple(float(v) for v in lo))
        object.__setattr__(self, "box_hi", tuple(float(v) for v in hi))
        object.__setattr__(self, "axis", tuple(float(v) for v in axis / np.linalg.norm(axis)))


@dataclass(frozen=True)
class GuardResult:
    q_cmd: np.ndarray             # joint target to stream, rad
    qd_cmd: np.ndarray            # its rate, rad/s
    flags: GuardFlag
    pose: Pose                    # the pose actually solved for (after step 1), of the type sent (a PaddlePose
                                  # when the bounce task sent one)


class PoseGuard:
    def __init__(self, cfg, arm, limits, q_start):
        """cfg: GuardConfig (the joint clamps, IK and margins); arm: scene.Arm (kinematics of the Lite 6 with its
        tool); limits: GuardLimits, the task's; q_start: the arm's joint angles at the start (the first seed and
        hold position)."""
        check_choice(cfg, "joint_limiter", JOINT_LIMITERS)
        self.cfg = cfg
        self.arm = arm
        self.limits = limits
        self.box_lo, self.box_hi = np.array(limits.box_lo), np.array(limits.box_hi)
        self.axis = np.array(limits.axis)
        self.qd_max = np.asarray(cfg.qd_max, float)
        self.hold_at(q_start)

    def hold_at(self, q):
        """Start (again) from the arm at rest at joint angles q: the next targets are stepped from there."""
        self.q_cmd = np.array(q, float)
        self.qd_cmd = np.zeros(6)
        self.q_target_prev = None         # last tick's joint target before the clamps (its speed feeds "braking")
        self.target_speed_prev = None     # ... and that target's speed (its change feeds "braking_acc")

    def guard(self, pose, dt):
        """One tick: pose -> GuardResult."""
        flags = GuardFlag.OK

        # 1. Workspace box and orientation limit.
        pose, box_flags = self.clamp_pose(pose)
        flags |= box_flags

        # 2. IK seeded from the last target; reject failures and near-singular solutions.
        q_raw, solved = self.solve_ik(pose)
        if not solved:
            flags |= GuardFlag.IK_FAILED
            q_raw = self._hold_target()
        elif not self.is_safe_configuration(q_raw):
            flags |= GuardFlag.NEAR_SINGULARITY
            q_raw = self._hold_target()

        # 3. Joint speed and acceleration clamps.
        q_cmd, qd_cmd, clamp_flags = self.limit_joint_step(q_raw, dt)
        self.q_cmd, self.qd_cmd = q_cmd, qd_cmd
        return GuardResult(q_cmd.copy(), qd_cmd.copy(), flags | clamp_flags, pose)

    def _hold_target(self):
        """A rejected tick's joint target: the last streamed angles, standing still. The limiters then brake every
        joint to a stop. ("braking" reads a target's speed from its change since last tick: without marking the held
        target still, that speed would be the joint's own and the joint would coast on into the region the IK just
        rejected.)"""
        self.q_target_prev = self.q_cmd.copy()
        self.target_speed_prev = None
        return self.q_cmd.copy()

    # -- the three steps ----------------------------------------------------------------------------------------------
    def clamp_pose(self, pose):
        """-> (pose inside the box and orientation limit, GuardFlag)."""
        flags = GuardFlag.OK
        p = pose.position
        p_clamped = np.clip(p, self.box_lo, self.box_hi)
        if np.any(p_clamped != p):
            flags |= GuardFlag.CLAMPED_TO_BOX
            pose = pose.with_position(p_clamped)
        tilt_max = math.radians(self.limits.max_tilt_deg)
        n, axis = pose.tool_axis, self.axis
        along = float(n @ axis)
        tilt = math.acos(max(-1.0, min(1.0, along / np.linalg.norm(n))))
        if tilt > tilt_max:
            flags |= GuardFlag.CLAMPED_TILT
            across = n - along * axis                  # turned back toward the axis in the plane of the two
            if np.linalg.norm(across) < 1e-12:         # exactly opposite the axis: no such plane, tip toward heading
                across = pose.heading - float(pose.heading @ axis) * axis
            across = across / np.linalg.norm(across)
            pose = pose.with_tool_axis(math.cos(tilt_max) * axis + math.sin(tilt_max) * across)
        return pose, flags

    def solve_ik(self, pose):
        """-> (q, solved): damped least squares seeded from q_cmd, a few iterations."""
        c = self.cfg
        q, err_pos, err_rot, _ = self.arm.ik(pose.position, pose.tool_axis, self.q_cmd, tol_p=1e-6, tol_r=1e-6,
                                             iters=c.ik_iterations, h_target=pose.heading)
        solved = bool(np.all(np.isfinite(q))) and err_pos < c.ik_tolerance and err_rot < c.ik_tolerance
        return q, solved

    def is_safe_configuration(self, q):
        """Wrist away from its singularity, wrist centre inside the reach rule, every joint inside its range."""
        c = self.cfg
        wrist_from_singular = abs(math.remainder(float(q[4]), 2 * math.pi))
        if wrist_from_singular < math.radians(c.wrist_singular_margin_deg):
            return False
        limit_margin = np.minimum(q - self.arm.qrange[:, 0], self.arm.qrange[:, 1] - q)
        if np.min(limit_margin) < math.radians(c.joint_limit_margin_deg):
            return False
        return self.arm.envelope(q, with_column=False)["reach"] >= c.reach_margin

    def limit_joint_step(self, q_raw, dt):
        """-> (q_cmd, qd_cmd, GuardFlag): the step toward q_raw within the acceleration, then the speed, clamp.

        joint_limiter "rate" (the design notes): a plain rate limiter. A target out of reach is approached at the
        limits and overshot, since the joint only starts to decelerate once it is past; behind the Cartesian shaper
        the datasheet's 20 rad/s^2 still binds on a quarter of a bouncing run's ticks (joint 2), and those overshoots
        throw the face centimetres off its path.
        joint_limiter "braking": each joint closes on its target no faster than it can still brake to a stop on it
        (bouncer/geometry.py stop_speed, relative to the target's own speed), so it never overshoots a target moving at
        a steady speed. But it counts on its full deceleration, and when the target itself accelerates toward the
        joint (the shaped command reversing at more than the joint can) that deceleration isn't there: the joint
        overshoots, chases back, and settles into a swing far larger than the command's.
        joint_limiter "braking_acc" (the default): as "braking", with the braking it counts on reduced by the
        target's own acceleration toward the joint (never below brake_floor x qdd_max). A 2 cm, 3 Hz stroke (27 rad/s^2
        asked of joint 2) is followed within 3.7 deg instead of 6.6 ("braking") or 17.5 ("rate"); on the standard
        drops at 20 rad/s^2: 141 passes against 122 for "braking" (docs/control-and-simulation.md, "Results").
        Scaling every joint's change of speed by one factor instead (joints kept in step) was tried and passed fewer
        drops."""
        c = self.cfg
        a = c.qdd_max
        qd_wanted = (q_raw - self.q_cmd) / dt
        if c.joint_limiter in ("braking", "braking_acc"):
            target_speed = np.zeros(6) if self.q_target_prev is None else (q_raw - self.q_target_prev) / dt
            gap = q_raw - self.q_cmd
            a_brake = np.full(6, a)
            if c.joint_limiter == "braking_acc" and self.target_speed_prev is not None:
                # The gap closes under the joint's deceleration less the target's own acceleration toward it.
                target_acc = (target_speed - self.target_speed_prev) / dt
                a_brake = np.clip(a + target_acc * np.sign(gap), c.brake_floor * a, a)
            closing = stop_speed(np.abs(gap), a_brake, dt)
            qd_wanted = target_speed + np.clip(gap / dt - target_speed, -closing, closing)
            self.target_speed_prev = target_speed
        self.q_target_prev = np.array(q_raw, float)
        flags = GuardFlag.OK
        qd = np.clip(qd_wanted, self.qd_cmd - a * dt, self.qd_cmd + a * dt)
        if np.any(np.abs(qd - qd_wanted) > 1e-12):
            flags |= GuardFlag.ACCEL_CLAMPED
        qd_fast = qd
        qd = np.clip(qd, -self.qd_max, self.qd_max)
        if np.any(qd != qd_fast):
            flags |= GuardFlag.SPEED_CLAMPED
        return self.q_cmd + qd * dt, qd, flags


def joint_margins_deg(arm, q):
    """Diagnostics: the guard's margins at q, in degrees (wrist from singular, joints from limits)."""
    return {"wrist_deg": math.degrees(abs(math.remainder(float(q[4]), 2 * math.pi))),
            "limits_deg": math.degrees(float(np.min(np.minimum(q - arm.qrange[:, 0], arm.qrange[:, 1] - q))))}
