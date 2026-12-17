"""The paddle as the arm's tool, for the bounce task: the guard limits it bounces within and the Tool the real arm is
told about. Both arm backends get these from here (bouncer/bounce/sim/backend.py, bouncer/bounce/control/live.py).

The values are the ones the bounce code has always used: a box around the nominal face point and a face tilt from +z
(GuardConfig's box_* and tilt_max_deg), the paddle's payload from Lite6Config, and the TCP at the paddle face as the
MuJoCo model places it. None of them is measured yet (docs/measurements-to-verify.md).
"""

import numpy as np

from bouncer.robot.guard import GuardLimits
from bouncer.robot.lite6 import tcp_offset_from_model
from bouncer.robot.tool import Tool


def guard_limits(guard_cfg, face_nominal):
    """The face centre within box_half_xy of face_nominal across, box_below under it and box_above over it; the face
    normal within tilt_max_deg of +z. guard_cfg: GuardConfig; face_nominal: base frame, m."""
    c, nominal = guard_cfg, np.asarray(face_nominal, float)
    return GuardLimits(box_lo=nominal + [-c.box_half_xy, -c.box_half_xy, -c.box_below],
                       box_hi=nominal + [c.box_half_xy, c.box_half_xy, c.box_above],
                       axis=(0.0, 0.0, 1.0), max_tilt_deg=c.tilt_max_deg)


def paddle_tool(arm, lite6_cfg):
    """The paddle on its clamp: the TCP at the face centre (x along the handle, z out of the face), from the model
    the guard solves with; the payload from lite6_cfg (Lite6Config). arm: scene.Arm."""
    return Tool(name="paddle", tcp_offset=tcp_offset_from_model(arm), payload_kg=lite6_cfg.payload_kg,
                payload_com_mm=lite6_cfg.payload_com_mm)
