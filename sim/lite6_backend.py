"""The real UFACTORY Lite 6 behind the ArmBackend interface (sim/backend.py), through UFACTORY's xArm Python SDK
(pip install xarm-python-sdk) in Mode 1: online joint streaming with set_servo_angle_j.

    pose -> PoseGuard (same as the simulated arm) -> joint target -> set_servo_angle_j

Start-up, in order (connect()):
  1. connect, clear errors and warnings, enable motion
  2. set the paddle's payload and TCP offset (so the arm's own TCP report is the face centre)
  3. Mode 0 (position): move slowly to the start joint pose and wait. Servo mode streams targets relative to where the
     arm is, so the first streamed target must equal the arm's actual angles; starting anywhere else would be a jump
  4. check the arm reached it, then Mode 1 (servo), state 0 (ready)

Every tick: guard, stream, read the latest joint angles from the SDK's report thread (arm.angles; a blocking
get_servo_angle call each tick would stall the loop on a network round trip).

shutdown(): state 4 (stop) and disconnect; the control loop calls it from its `finally`, so Ctrl+C or an exception
always stops the arm.

The joint order and zero angles are the Menagerie model's (from UFACTORY's xarm_ros2 URDF), which should match the
controller's; sim/lite6_check.py compares the two on the arm before anything streams.
"""

import math

import numpy as np

from sim.backend import ArmFeedback
from sim.guard import PoseGuard


class Lite6Backend:
    def __init__(self, control_cfg, arm_cfg, arm, q_start, xarm_api_factory=None):
        """control_cfg: ControlConfig; arm_cfg: Lite6Config (IP, payload, TCP offset, start speed); arm: scene.Arm
        (kinematics for the guard); q_start: the start joint pose, rad; xarm_api_factory: callable(ip) -> XArmAPI
        (tests pass a fake; default: the real SDK)."""
        self.cfg = arm_cfg
        self.guard = PoseGuard(control_cfg.guard, arm, control_cfg.face_nominal, q_start)
        self.q_start = np.array(q_start, float)
        self._factory = xarm_api_factory
        self.api = None

    def connect(self):
        """Steps 1-4 of the module docstring. Raises if the arm reports an error or misses the start pose."""
        raise NotImplementedError

    def send_pose_guarded(self, pose, dt):
        result = self.guard.guard(pose, dt)
        code = self.api.set_servo_angle_j(list(result.q_cmd), is_radian=True)
        return ArmFeedback(result.q_cmd, self._latest_angles(), result.flags, int(code))

    def shutdown(self):
        """Stop the arm (state 4) and disconnect. Safe to call twice and before connect()."""
        raise NotImplementedError

    def _latest_angles(self):
        """The six joint angles from the SDK's report thread, rad."""
        raise NotImplementedError


def tcp_offset_from_model(arm):
    """[x, y, z (mm), roll, pitch, yaw (rad)] of the paddle face in the flange frame, for set_tcp_offset."""
    raise NotImplementedError


def deg(a):
    return math.degrees(a)
