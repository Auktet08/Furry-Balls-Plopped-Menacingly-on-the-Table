"""The safety guard: paddle pose in, safe joint target out. Every arm backend runs it before it streams anything, so
the simulated arm and the real Lite 6 get exactly the same joint targets for the same poses.

Per tick, in order:
  1. Workspace box and tilt check: a pose outside the box (around the nominal face point) or tilted past the guard's
     clamp is clamped back inside, and flagged.
  2. Inverse kinematics for the face centre, normal and handle heading, seeded from the last joint target. A pose
     the IK can't reach, or a solution near the wrist singularity (joint 5 near 0), past the reach rule or near a
     joint limit, is rejected: the target becomes "stay where you are" and step 3 brings the arm to a smooth stop.
  3. Joint speed and acceleration clamps on the step from the last target: what our own code promises the arm never
     to ask for, whatever the controllers above it do.

Owns (single writer):  q_cmd, qd_cmd (the last joint target and its rate).
"""

import enum
import math
from dataclasses import dataclass

import numpy as np

from sim.geometry import PaddlePose


class GuardFlag(enum.IntFlag):
    """What the guard changed this tick (several can be set). Logged every cycle."""
    OK = 0
    CLAMPED_TO_BOX = 1            # the pose was outside the workspace box
    CLAMPED_TILT = 2              # the pose was tilted past the guard's clamp
    IK_FAILED = 4                 # no IK solution: holding position
    NEAR_SINGULARITY = 8          # the solution was too close to a singularity or limit: holding position
    SPEED_CLAMPED = 16            # the joint speed clamp acted
    ACCEL_CLAMPED = 32            # the joint acceleration clamp acted


@dataclass(frozen=True)
class GuardResult:
    q_cmd: np.ndarray             # joint target to stream, rad
    qd_cmd: np.ndarray            # its rate, rad/s
    flags: GuardFlag
    pose: PaddlePose              # the pose actually solved for (after the box and tilt clamps)


class PoseGuard:
    def __init__(self, cfg, arm, face_nominal, q_start):
        """cfg: GuardConfig; arm: scene.Arm (kinematics of the Lite 6 with its paddle); face_nominal: the box's
        centre (base frame, m); q_start: the arm's joint angles at the start (the first seed and hold position)."""
        self.cfg = cfg
        self.arm = arm
        self.face_nominal = np.asarray(face_nominal, float)
        self.qd_max = np.asarray(cfg.qd_max, float)
        self.q_cmd = np.array(q_start, float)
        self.qd_cmd = np.zeros(6)

    def guard(self, pose, dt):
        """One tick: pose -> GuardResult."""
        flags = GuardFlag.OK

        # 1. Workspace box and tilt.
        pose, box_flags = self.clamp_pose(pose)
        flags |= box_flags

        # 2. IK seeded from the last target; reject failures and near-singular solutions.
        q_raw, solved = self.solve_ik(pose)
        if not solved:
            flags |= GuardFlag.IK_FAILED
            q_raw = self.q_cmd.copy()
        elif not self.is_safe_configuration(q_raw):
            flags |= GuardFlag.NEAR_SINGULARITY
            q_raw = self.q_cmd.copy()

        # 3. Joint speed and acceleration clamps.
        q_cmd, qd_cmd, clamp_flags = self.limit_joint_step(q_raw, dt)
        self.q_cmd, self.qd_cmd = q_cmd, qd_cmd
        return GuardResult(q_cmd.copy(), qd_cmd.copy(), flags | clamp_flags, pose)

    # -- the three steps ----------------------------------------------------------------------------------------------
    def clamp_pose(self, pose):
        """-> (pose inside the box and tilt limit, GuardFlag)."""
        raise NotImplementedError

    def solve_ik(self, pose):
        """-> (q, solved): damped least squares seeded from q_cmd, a few iterations."""
        raise NotImplementedError

    def is_safe_configuration(self, q):
        """Wrist away from its singularity, wrist centre inside the reach rule, every joint inside its range."""
        raise NotImplementedError

    def limit_joint_step(self, q_raw, dt):
        """-> (q_cmd, qd_cmd, GuardFlag): the step toward q_raw within the acceleration, then the speed, clamp."""
        raise NotImplementedError


def joint_margins_deg(arm, q):
    """Diagnostics: the guard's margins at q, in degrees (wrist from singular, joints from limits)."""
    return {"wrist_deg": math.degrees(abs(math.remainder(float(q[4]), 2 * math.pi))),
            "limits_deg": math.degrees(float(np.min(np.minimum(q - arm.qrange[:, 0], arm.qrange[:, 1] - q))))}
