"""The simulated Lite 6 behind the ArmBackend interface (bouncer/robot/backend.py).

    pose -> PoseGuard (same as the real arm) -> joint target -> command-path model (the arm's dead time, servo
    smoothing and joint clamps, bouncer/bounce/sim/command_path.py) -> actual joint angles and speeds

The world (bouncer/bounce/sim/world.py) reads q_actual / qd_actual every physics step to place the arm in MuJoCo; in a
live ghost run (real ball, simulated arm) nothing steps physics and the arm is only drawn.

mount_tilt is a true-world error the controller doesn't know about: the paddle sits on the flange tilted by this
rotation, so the face the guard solves for is not quite the face the ball meets. SimWorld writes it (grip slip).

The guard's limits are the paddle's (bouncer/bounce/paddle.py guard_limits): this backend is the bounce task's.
"""

import numpy as np

from bouncer.bounce.paddle import guard_limits
from bouncer.bounce.sim.command_path import CommandPath
from bouncer.robot.backend import ArmFeedback
from bouncer.robot.guard import PoseGuard


class MuJoCoSimBackend:
    def __init__(self, control_cfg, arm_response_cfg, arm, q_start, rng, mount_tilt=None):
        """control_cfg: ControlConfig; arm_response_cfg: ArmResponseConfig; arm: scene.Arm; q_start: joint angles
        the arm starts at rest on; mount_tilt: 3x3 rotation of the paddle on its mount (None: none)."""
        limits = guard_limits(control_cfg.guard, control_cfg.face_nominal)
        self.guard = PoseGuard(control_cfg.guard, arm, limits, q_start)
        self.response = CommandPath(arm_response_cfg, control_cfg.dt, q_start, rng)
        self.mount_tilt = np.eye(3) if mount_tilt is None else np.asarray(mount_tilt, float)
        self.q_actual = np.array(q_start, float)
        self.qd_actual = np.zeros(6)

    def send_tcp_pose(self, pose, dt):
        result = self.guard.guard(self._with_mount_tilt(pose), dt)
        self.q_actual, self.qd_actual = self.response.step(result.q_cmd)
        return ArmFeedback(result.q_cmd, self.q_actual.copy(), result.flags, 0)

    def send_pose_guarded(self, pose, dt):
        """A PaddlePose has the members the guard reads (bouncer/geometry.py), so it goes through as it is."""
        return self.send_tcp_pose(pose, dt)

    def shutdown(self):
        """Nothing to stop: the simulated arm just stops receiving targets."""

    def _with_mount_tilt(self, pose):
        """The pose the arm must take for the real (tilted) face to be where the controller wants it is the one the
        guard solves for when the model's face is tilted the same way: rotate the intended normal by mount_tilt."""
        if np.array_equal(self.mount_tilt, np.eye(3)):
            return pose
        return pose.with_tool_axis(self.mount_tilt @ pose.tool_axis)
