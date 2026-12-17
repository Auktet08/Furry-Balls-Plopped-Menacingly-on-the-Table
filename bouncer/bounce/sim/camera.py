"""The simulated vision process: what the control loop would receive over UDP if the real cameras watched the sim
ball. It is a ball source (drain(t_now) -> [BallPoint]), like bouncer.bounce.ball_link.UdpBallSource.

The controller never sees the true ball. Each frame:
  - is exposed every 1/rate s; a share `late_frac` of frames is missing (the real bar loses ~4%);
  - is stamped with uniform +/- `jitter`, and during alias stretches one frame period late (the tracker's one-frame
    stamp alias, which moves impact and apex times by up to ~6-11 ms on recorded takes);
  - is hidden while the ball is near the paddle: from `dropout_window`/2 before each contact (from the ball's
    ballistic time to reach the paddle) to `dropout_window`/2 after it. Default 168 ms, the longest paddle-hidden
    contact on the recorded takes;
  - gets Gaussian position noise per axis, and a calibration error: the tracker-to-base transform the vision process
    applies differs from the true one by calib_offset and calib_rotvec_deg;
  - becomes available `latency` s after exposure (glass-to-glass latency).

Stamps don't include the latency: the vision process stamps the capture time.
"""

import math

import numpy as np

from bouncer.bounce.ball_link import BallPoint
from bouncer.geometry import rotvec_to_matrix


def nominal_tracker_transform(face):
    """Tracker frame -> base frame the vision process believes in: z up, turned 30 deg about z, origin near the bounce
    zone (an arbitrary but fixed choice, so a rotation error pivots about a realistic point)."""
    c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    return R, np.asarray(face, float) + [0.10, -0.05, -0.10]


class SimCamera:
    def __init__(self, cfg, face, g, rng):
        """cfg: CameraConfig; face: nominal face centre (for the transform's pivot); g: true gravity."""
        self.cfg, self.g, self.rng = cfg, g, rng
        self.period = 1.0 / cfg.rate
        self.R_nom, self.o_nom = nominal_tracker_transform(face)
        self.R_true = self.R_nom @ rotvec_to_matrix(np.radians(cfg.calib_rotvec_deg))
        self.o_true = self.o_nom + np.asarray(cfg.calib_offset, float)
        self.next_exposure = rng.uniform(0, self.period)
        self.alias = False
        p_leave = self.period / max(cfg.alias_stretch, self.period)      # chance per frame to leave a stretch
        self.p_enter_alias = p_leave * cfg.alias_frac / max(1 - cfg.alias_frac, 1e-9)
        self.p_leave_alias = p_leave
        self.pending = []             # (t_available, BallPoint), in exposure order
        self.n_frames = self.n_hidden = self.n_missing = 0

    # -- capture side (true world) ---------------------------------------------------------------------------
    def hidden(self, t, v, h_above, t_last_contact):
        """Ball near a contact: within half the dropout window after the last contact, or ballistically less than
        half the window before reaching the paddle (h_above: ball bottom above the paddle surface)."""
        half = 0.5 * self.cfg.dropout_window
        if half <= 0:
            return False
        if t_last_contact is not None and t - t_last_contact < half:
            return True
        if h_above <= 0:
            return True
        vz = v[2]
        t_to_paddle = (vz + math.sqrt(vz * vz + 2 * self.g * h_above)) / self.g
        return t_to_paddle < half

    def expose(self, t, p, v, h_above, t_last_contact):
        """Call every physics step with the true ball state; takes a frame when one is due."""
        if t < self.next_exposure:
            return
        t_exp = self.next_exposure
        self.next_exposure += self.period
        if self.rng.random() < (self.p_leave_alias if self.alias else self.p_enter_alias):
            self.alias = not self.alias
        if self.rng.random() < self.cfg.late_frac:
            self.n_missing += 1
            return
        if self.hidden(t, v, h_above, t_last_contact):
            self.n_hidden += 1
            return
        p_measured = np.asarray(p, float) + self.rng.normal(0, self.cfg.noise, 3)
        p_tracker = self.R_true.T @ (p_measured - self.o_true)       # what the tracker reports
        p_base = self.R_nom @ p_tracker + self.o_nom                  # what the vision process sends
        stamp = t_exp + self.rng.uniform(-self.cfg.jitter, self.cfg.jitter) + (self.period if self.alias else 0)
        self.pending.append((t_exp + self.cfg.latency, BallPoint(stamp, p_base)))
        self.n_frames += 1

    # -- control side ----------------------------------------------------------------------------------------------
    def drain(self, t_now):
        """Every point available by t_now, in order."""
        n = 0
        while n < len(self.pending) and self.pending[n][0] <= t_now:
            n += 1
        out = [pt for _, pt in self.pending[:n]]
        del self.pending[:n]
        return out
