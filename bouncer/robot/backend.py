"""What every arm backend promises the tasks above it. Swapping the simulated arm for the real Lite 6 is swapping the
backend object.

    send_tcp_pose(pose, dt) -> ArmFeedback       guard a TCP pose (geometry.Pose), stream the joint target, report
    send_pose_guarded(pose, dt) -> ArmFeedback   the same for the bounce task's PaddlePose: an adapter onto
                                                 send_tcp_pose (bouncer/bounce/control/loop.py calls it)
    shutdown()                                   stop the arm cleanly (called from the loop's `finally`)

Implementations (tests/test_arm_backend_contract.py runs one suite against both):
    bouncer/bounce/sim/backend.py   MuJoCoSimBackend: the arm's response is the command-path model, its pose MuJoCo's
    bouncer/robot/lite6.py          Lite6Backend: UFACTORY's xArm SDK in Mode 1 (joint streaming)
Both run the same PoseGuard (bouncer/robot/guard.py), with the task's GuardLimits.
"""

from dataclasses import dataclass
from typing import Protocol

import numpy as np

from bouncer.geometry import PaddlePose, Pose
from bouncer.robot.guard import GuardFlag


@dataclass(frozen=True)
class ArmFeedback:
    q_cmd: np.ndarray                 # the joint target streamed this tick, rad
    q_actual: np.ndarray | None       # the arm's latest reported joint angles, rad (None if not available)
    guard_flags: GuardFlag            # what the guard changed this tick
    backend_code: int = 0             # the backend's own status (xArm SDK return code; 0 = ok)


class ArmBackend(Protocol):
    def send_tcp_pose(self, pose: Pose, dt: float) -> ArmFeedback: ...

    def send_pose_guarded(self, pose: PaddlePose, dt: float) -> ArmFeedback: ...

    def shutdown(self) -> None: ...
