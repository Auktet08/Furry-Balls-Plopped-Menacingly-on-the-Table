"""Target shaper: what our own code does to the paddle target before the inverse kinematics, on an arm whose joints
can't accelerate as hard as the mirror's command asks.

The mirror's target has sharp corners: every camera frame refits the ball's parabola and moves the command a
little, and a new flight's fit is blended in over 50 ms. Through the arm's own smoothing those corners ask for
paddle accelerations of 30-40 m/s^2 for a few ticks. On the UR10e that is 30-60 rad/s^2 at the joints. The Lite 6
needs 3-4 rad/s^2 per m/s^2 vertically and 4.5-6 sideways at its working point, so its 20 rad/s^2 allows about
5 m/s^2. Past the limit the command path saturates and overshoots, and the bounce is lost (sim/README.md, "Lite 6").

Each component of the face centre (x, y, z) and of the face normal goes through an acceleration- and
speed-limited tracker that never overshoots:
    v_want = target speed + (closing speed, no more than can still be braked to a stop within the gap)
    v      = v_want, within a_max * dt of the last tick's speed and within the speed limit
While the target moves within the limits it is followed exactly, so it adds no lag and the mirror's look-ahead
needs no change; only the corners are rounded off. The mirror's own path asks for about alpha * g (~1 m/s^2)
plus the turn at a contact, well inside the vertical limit.

Shaping the joints one by one instead was tried and failed: it pulls the joints out of step, so the face drifts
and tilts. On the arm this runs in the sending loop, before the inverse kinematics.
"""

import math

import numpy as np


class Shaper:
    """The limited tracker for one vector, per component."""

    def __init__(self, q0, a_max, qd_max, dt):
        self.q = np.array(q0, float)
        self.v = np.zeros_like(self.q)
        self.r_prev = self.q.copy()
        self.a = np.broadcast_to(np.asarray(a_max, float), self.q.shape).copy()
        self.qd_max = np.broadcast_to(np.asarray(qd_max, float), self.q.shape).copy()
        self.dt = dt
        self.active = 0                       # ticks on which the limits changed the command

    def step(self, r):
        """Next shaped value for this tick's target r."""
        r = np.asarray(r, float)
        dt, a = self.dt, self.a
        r_dot = (r - self.r_prev) / dt
        self.r_prev = r.copy()
        e = r - self.q
        # landing on the target this tick needs e / dt; relative to the target's own speed, allow only what can
        # still be braked to a stop within the gap at a_max. In discrete time: the largest v whose run of speeds
        # v, v - a dt, ..., v - n a dt (each held one tick, the last no more than a dt) covers exactly |e|
        ae = np.abs(e)
        n = np.floor((np.sqrt(1 + 8 * ae / (a * dt * dt)) - 1) / 2)
        stop = (ae / dt + a * dt * n * (n + 1) / 2) / (n + 1)
        v_want = r_dot + np.clip(e / dt - r_dot, -stop, stop)
        v = np.clip(v_want, self.v - a * dt, self.v + a * dt)
        v = np.clip(v, -self.qd_max, self.qd_max)
        if np.any(np.abs(v - v_want) > 1e-12):
            self.active += 1
        self.v = v
        self.q = self.q + v * dt
        return self.q.copy()


class TargetShaper:
    """Shapes the paddle target (face centre and normal) before the inverse kinematics, so the joints stay in step
    and the geometry is kept: position with acc (m/s^2, per axis x, y, z) and speed (m/s) limits, the normal's components
    with tilt_acc (rad/s^2, small angles)."""

    def __init__(self, p0, n0, acc, speed, tilt_acc, dt):
        self.p = Shaper(p0, acc, speed, dt)
        self.n = Shaper(n0, tilt_acc, 10.0, dt)

    @property
    def active(self):
        return self.p.active + self.n.active

    def step(self, p, n):
        n_s = self.n.step(n)
        return self.p.step(p), n_s / np.linalg.norm(n_s)


def make(cfg_controller, cfg_command, p0, n0):
    """The run's target shaper, or None when ControllerConfig.shape_acc is None (targets go to the IK as they
    are)."""
    c = cfg_controller
    if c.shape_acc is None:
        return None
    xy = c.shape_acc if c.shape_acc_xy is None else c.shape_acc_xy
    return TargetShaper(p0, n0, [xy, xy, c.shape_acc], c.shape_speed, c.shape_tilt_acc, cfg_command.dt)
