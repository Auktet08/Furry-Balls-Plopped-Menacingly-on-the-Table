"""Cartesian target shaper: rounds off the corners of the paddle pose command before the guard's inverse kinematics,
so the Lite 6's joints can follow it in step.

Why. The mirror's command has corners: refits nudge it, a new flight's fit takes over, the paddle turns round at a
contact. Through the arm's smoothing those corners ask for paddle accelerations of 30-40 m/s^2 for a few ticks. At
the working point the Lite 6 needs 3-4 rad/s^2 of joint acceleration per m/s^2 vertically and 4.5-6 sideways, so its
20 rad/s^2 allows about 5 m/s^2. The guard's joint clamps then act joint by joint, by different amounts, which pulls
the joints out of step: the face lags the command by centimetres and drifts off its line (0/200 on the standard
drops without the shaper, on both the old code and branch 1; sim/README.md, "Results").

What. Each component of the face centre (x, y, z) and of the face normal goes through an acceleration- and
speed-limited tracker that never overshoots:

    v_want = the target's own speed + (closing speed, no more than can still be braked to a stop within the gap)
    v      = v_want, within a_max * dt of the last tick's speed and within the speed limit

While the target moves within the limits it is followed exactly, so the shaper adds no lag and the mirror's
look-ahead needs no change; only the corners are rounded off. The mirror's own path asks for about alpha * g
(~1 m/s^2) plus the turn at a contact, well inside the vertical limit.

Where. In the control loop, between the pose the controllers build and the backend's guard (sim/live.py), so the
simulated and the real arm get the same shaped command. The guard's joint clamps stay as the backstop.

Owns (single writer): the shaped pose and its rates. Never reset: it always starts from where the paddle is.
"""

import numpy as np

from sim.geometry import PaddlePose, roll_pitch_from_normal


class RateLimitedTracker:
    """The limited tracker for one vector, per component."""

    def __init__(self, x0, a_max, v_max, dt):
        self.x = np.array(x0, float)
        self.v = np.zeros_like(self.x)
        self.target_prev = self.x.copy()
        self.a_max = np.broadcast_to(np.asarray(a_max, float), self.x.shape).copy()
        self.v_max = np.broadcast_to(np.asarray(v_max, float), self.x.shape).copy()
        self.dt = dt
        self.limited = False          # whether the limits changed this tick's value

    def step(self, target):
        """The next shaped value for this tick's target."""
        target = np.asarray(target, float)
        dt, a = self.dt, self.a_max
        target_speed = (target - self.target_prev) / dt
        self.target_prev = target.copy()
        gap = target - self.x
        # Landing on the target this tick needs gap / dt. Relative to the target's own speed, allow only what can
        # still be braked to a stop within the gap at a_max. In discrete time: the largest v whose run of speeds
        # v, v - a dt, ..., v - n a dt (each held one tick, the last no more than a dt) covers exactly |gap|.
        g = np.abs(gap)
        n = np.floor((np.sqrt(1 + 8 * g / (a * dt * dt)) - 1) / 2)
        stop_speed = (g / dt + a * dt * n * (n + 1) / 2) / (n + 1)
        v_want = target_speed + np.clip(gap / dt - target_speed, -stop_speed, stop_speed)
        v = np.clip(v_want, self.v - a * dt, self.v + a * dt)
        v = np.clip(v, -self.v_max, self.v_max)
        self.limited = bool(np.any(np.abs(v - v_want) > 1e-12))
        self.v = v
        self.x = self.x + v * dt
        return self.x.copy()


class PoseShaper:
    """Shapes a PaddlePose: face centre per axis (acc_xy, acc_xy, acc_z m/s^2; speed m/s) and face normal per
    component (tilt_acc rad/s^2, small angles). The handle heading (yaw) passes through."""

    TILT_SPEED = 10.0                 # rad/s: effectively no speed limit on the normal (the guard has one on joints)

    def __init__(self, cfg, pose0, dt):
        """cfg: ShaperConfig; pose0: the pose the paddle starts at; dt: control period, s."""
        self.position = RateLimitedTracker(pose0.position, [cfg.acc_xy, cfg.acc_xy, cfg.acc_z], cfg.speed, dt)
        self.normal = RateLimitedTracker(pose0.normal, cfg.tilt_acc, self.TILT_SPEED, dt)
        self.limited_ticks = 0        # ticks on which the shaper changed the command

    def step(self, pose):
        """The shaped pose for this tick's commanded pose."""
        p = self.position.step(pose.position)
        n = self.normal.step(pose.normal)
        if self.position.limited or self.normal.limited:
            self.limited_ticks += 1
        roll, pitch = roll_pitch_from_normal(n / np.linalg.norm(n))
        return PaddlePose(float(p[0]), float(p[1]), float(p[2]), float(roll), float(pitch), pose.yaw)
