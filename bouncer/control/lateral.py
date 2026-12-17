"""The slow lateral and tilt controller: where the face centre sits and which way the face points.

Sample and hold. Once per bounce, near the flight's apex (where the mirror's vertical speed is near zero), the
control loop calls commit_at_apex with the predicted impact. That sets two targets:

  xy target    the predicted impact point, clamped to a follow box of radius r_box around the nominal point
  tilt target  the reflection-law face normal n = normalize(v_out - v_in), v_in the predicted incoming velocity and
               v_out straight up at the launch speed for the target apex, plus a per-bounce drift integral that
               cancels a constant mount or table tilt; clamped per axis to +/- tilt_max

Every tick, step() slews the commands toward the targets at fixed rates, and freezes them freeze_before_impact_s
before a predicted impact, so lateral and tilt motion never competes with the vertical stroke for the Lite 6's
500 mm/s TCP speed budget at contact.

Owns (single writer):  xy_target, xy_cmd, tilt_target, tilt_cmd, drift_integral, prev_impact_xy.
Read by:               the control loop.

Level first bounces: on the first fall after a hand drop only ~4 frames exist when the commitment is made, too few
to measure the ball's sideways speed, so bounces 0..level_through_bounce keep the face level while the xy target
still moves under the predicted impact point.

Tilt is (roll, pitch) as in bouncer/geometry.py: the normal is Ry(pitch) Rx(roll) z_hat, so +pitch tips it toward +x and
+roll toward -y.
"""

import math

import numpy as np

from bouncer.geometry import clip_norm, move_toward, roll_pitch_from_normal


class LateralTiltController:
    def __init__(self, cfg, xy_nom):
        """cfg: LateralConfig; xy_nom: the face centre's nominal (x, y), base frame, m."""
        self.cfg = cfg
        self.xy_nom = np.asarray(xy_nom, float)
        self.tilt_max = math.radians(cfg.tilt_max_deg)
        self.tilt_slew_rate = math.radians(cfg.tilt_slew_deg_s)
        self.reset()

    def reset(self):
        self.xy_target = self.xy_nom.copy()
        self.xy_cmd = self.xy_nom.copy()
        self.tilt_target = np.zeros(2)        # (roll, pitch), rad
        self.tilt_cmd = np.zeros(2)
        self.drift_integral = np.zeros(2)     # I_k: tilt correction summed over bounces, (roll, pitch) rad
        self.prev_impact_xy = None

    def commit_at_apex(self, bounce_idx, p_impact, v_impact, v_out_z):
        """Called once per flight, near its apex. p_impact, v_impact: predicted impact point and incoming velocity
        (base frame); v_out_z: the launch speed that reaches the target apex."""
        impact_xy = np.asarray(p_impact, float)[:2]

        # 1. Clamped lateral follow box.
        self.xy_target = self.xy_nom + clip_norm(impact_xy - self.xy_nom, self.cfg.follow_box_radius)

        # 2. Level first bounces: a hand drop's first frames can't measure the sideways speed.
        if bounce_idx <= self.cfg.level_through_bounce:
            self.tilt_target = np.zeros(2)
            self.prev_impact_xy = impact_xy
            return

        # 3. Reflection-law face normal.
        tilt_reflect = np.array(reflection_tilt(v_impact, v_out_z))

        # 4. Per-bounce drift integral: cancels a constant mount or table tilt bias.
        if self.prev_impact_xy is not None:
            drift = impact_xy - self.prev_impact_xy
            self.drift_integral = self.drift_integral + self.cfg.drift_gain * drift_to_tilt(drift)
        self.prev_impact_xy = impact_xy

        # 5. Combine and clamp per axis.
        self.tilt_target = np.clip(tilt_reflect + self.drift_integral, -self.tilt_max, self.tilt_max)

    def step(self, t_now, dt, t_impact):
        """Rate-limited slews toward the targets, frozen shortly before a predicted impact. -> (xy_cmd, tilt_cmd)."""
        if t_impact is not None and (t_impact - t_now) < self.cfg.freeze_before_impact_s:
            return self.xy_cmd, self.tilt_cmd
        self.xy_cmd = move_toward(self.xy_cmd, self.xy_target, self.cfg.follow_speed * dt)
        self.tilt_cmd = move_toward(self.tilt_cmd, self.tilt_target, self.tilt_slew_rate * dt)
        return self.xy_cmd, self.tilt_cmd


def reflection_tilt(v_in, v_out_z):
    """(roll, pitch) of the face normal that turns incoming velocity v_in into a vertical launch:
    n = normalize(v_out - v_in), v_out = (0, 0, v_out_z)."""
    n = np.array([0.0, 0.0, v_out_z]) - np.asarray(v_in, float)
    return roll_pitch_from_normal(n)


def drift_to_tilt(drift_xy):
    """The (roll, pitch) direction that pushes the next bounce back against a drift of drift_xy (m): a drift toward
    +x needs the normal tipped toward -x (pitch < 0); toward +y, the normal toward -y (roll > 0)."""
    dx, dy = drift_xy
    return np.array([dy, -dx])
