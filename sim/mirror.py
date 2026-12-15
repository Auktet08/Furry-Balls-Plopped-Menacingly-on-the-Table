"""The mirror law: the paddle's height mirrors the ball's predicted height. No stroke, no clock.

    z_paddle(t) = z_nom - alpha * (b(t + tau_a))

b is the height of the ball's bottom above z_nom, predicted from the current flight's fixed-g parabola (the fit the
controller's impact prediction uses), and tau_a is the assumed command-path lag: the cell's lag plus `lag_err`.
Camera latency needs no allowance of its own, because the fit runs on exposure stamps and is evaluated at
t + tau_a. The paddle sinks while the ball rises, is lowest at the ball's apex, and rises while the ball falls,
so the two meet at z_nom with the paddle moving up at alpha times the ball's speed. The ball then leaves at
(e + (1 + e) alpha) times its incoming speed.

alpha is set once per flight from the flight's energy, as in Buehler, Koditschek and Kindlmann's mirror law
(restated by Brogliato et al. 1999, eq. 43: alpha_k = (1 - e)/(1 + e) + gamma/(1 + e) (v_d^2 - v_k^2)):
    alpha = alpha0 + energy_gain * (H_ref - H),   clamped to [alpha_min, alpha_max]
where H = E/g is the flight's apex above z_nom (a fixed-g parabola's energy is constant) and H_ref the target
apex. alpha0 defaults to the steady bounce's u / v_in at the target apex, with drag: u the paddle speed that
relaunches a ball arriving at v_in to the apex (the stroke design's numbers). Without drag that is
(1 - e)/(1 + e). Linearized, a gain of 1 / (2 H_ref (1 + e)), about 1.1 per metre for 25 cm, corrects an apex
error in one bounce, and the loop is stable below about twice that.

Gaps. The camera loses the ball for up to 168 ms around a contact:
  - before the contact, the last fit's parabola is evaluated down to its contact with z_nom;
  - after the contact, until the new flight has ARC_MIN frames, the ball is predicted to rebound by the impact law,
    with the assumed e_n and the paddle at alpha times the incoming speed. A bounce hidden end to end chains on to
    the next predicted rebound;
  - when the new flight's fit takes over, the difference it makes to the command is blended out over `blend` s,
    so the command doesn't step.
The turn at a contact. The plain law reverses the paddle at the contact, from +alpha v_in to -alpha v_out within one
control tick. Through the command path that fails twice (sim/README.md, "Third pass"): the arm's smoothing turns
the paddle round before the ball arrives, so it meets the ball moving down, and the reversal drives the joints into
their acceleration clamp. So after a predicted contact (in look-ahead time) the paddle
  - keeps rising on the incoming mirror path for hold_share x tau_a, about the smoothing filter's share of the lag;
  - then joins the rebound's mirror path along a cubic (position and speed continuous), meeting it at rejoin_frac
    of the rebound's flight, partway down its fall.
Every approach is still the plain mirror, which is what sets the impact speed and timing.

Frames belong to the next flight once their stamps are past the current flight's predicted contact (plus EDGE_S).
A gap of more than GAP_S among those frames means a whole bounce was hidden in it, and the next flight starts over.

Start. Before the first fit of a drop the paddle waits at the mirror's pose for the target apex,
z_nom - alpha0 H_ref. The first fall is fitted once FIRST_MIN frames show the ball 1 cm below where it was held.
Starting the mirror there outright makes the command jump (up to 2.5 cm when a high drop's energy term sets alpha
to 0), and the paddle met the ball still moving fast (sim/README.md, "Third pass"). So with ease_first, alpha starts
at the value that puts the mirror at the start pose and eases (smoothstep) to the flight's alpha by the predicted
contact. The impact speed depends only on alpha at the contact, where the ball's height is 0.
"""

import math

import numpy as np

from sim.controller import ARC_MIN, EDGE_S, FIRST_MIN, fit_parabola

GAP_S = 0.1            # s; a gap this long among a flight's frames hides a whole bounce
REST_V = 0.05          # m/s; a predicted rebound slower than this is a ball at rest on the paddle
MAX_CHAIN = 20         # predicted rebounds followed at most


class Flight:
    """One flight: b(t) = b0 + v0 (t - t0) - g/2 (t - t0)^2, the ball bottom's height above z_nom; its alpha; and
    its contact t_hit, the later time b comes down to 0 (None if the parabola never reaches z_nom)."""

    def __init__(self, t0, b0, v0, g, alpha, fitted):
        self.t0, self.b0, self.v0, self.g, self.alpha, self.fitted = t0, b0, v0, g, alpha, fitted
        self.h = b0 + v0 * v0 / (2 * g)                     # apex above z_nom (E/g)
        self.t_hit = t0 + (v0 + math.sqrt(2 * g * self.h)) / g if self.h >= 0 else None
        self.next = None                                     # the predicted rebound, once worked out

    def b(self, t):
        s = t - self.t0
        return self.b0 + self.v0 * s - 0.5 * self.g * s * s

    def db(self, t):
        return self.v0 - self.g * (t - self.t0)

    def t_launch(self):
        """The earlier time b is 0 (the contact this flight started from, if it started at z_nom)."""
        return None if self.h < 0 else self.t0 + (self.v0 - math.sqrt(2 * self.g * self.h)) / self.g

    def v_hit(self):
        """Speed at the contact (downward, positive)."""
        return math.sqrt(2 * self.g * self.h)


class Mirror:
    def __init__(self, cfg, des, face_z, ball_r, g, lag, e_n):
        """des: the stroke design for the target apex and assumed e_n (sim.stroke.design); face_z: working-point
        face height; lag: the controller's model of the command path's total lag, s; e_n: the run's restitution."""
        self.cfg, self.g = cfg, g
        self.h_ref = des.apex
        self.alpha0 = cfg.alpha0 if cfg.alpha0 is not None else des.u / des.v_in
        self.e = cfg.e_assumed if cfg.e_assumed is not None else e_n
        self.look = lag + cfg.lag_err                       # tau_a
        self.z_ball0 = face_z + cfg.z_nom + ball_r          # ball-centre height at contact with the face at z_nom
        self.v_out = des.v_out                              # launch speed for the target apex (reflection-law tilt)
        self.z_start = cfg.z_nom - self.alpha0 * self.h_ref
        self.frames = []                                    # (stamp, p) of the current flight
        self.next_frames = []                               # ... of the next one (stamps past the predicted contact)
        self.flight = None                                  # the current flight's fit
        self.prev = None                                    # the flight before it, while the paddle rejoins
        self.hold = cfg.hold_share * max(self.look, 0.0)
        self.blend = None                                   # (t, offset) of a takeover being blended out
        self.ease = None                                    # first fall: (look-ahead time at its first fit, alpha)
        self.log = []                                       # one record per predicted contact the command passed

    def alpha(self, h):
        c = self.cfg
        return min(c.alpha_max, max(c.alpha_min, self.alpha0 + c.energy_gain * (self.h_ref - h)))

    def fit(self, frames):
        t0, _, _, cz = fit_parabola([s for s, _ in frames], [p for _, p in frames], self.g)
        b0, v0 = cz[0] - self.z_ball0, cz[1]
        return Flight(t0, b0, v0, self.g, self.alpha(b0 + v0 * v0 / (2 * self.g)), True)

    def rebound(self, f):
        """The flight after f's contact, by the impact law with the assumed e_n and the paddle at alpha v_in."""
        if f.next is None:
            v_out = (self.e + (1 + self.e) * f.alpha) * f.v_hit()
            if v_out < REST_V:
                return None
            f.next = Flight(f.t_hit, 0.0, v_out, self.g, self.alpha(v_out * v_out / (2 * self.g)), False)
        return f.next

    # -- inputs ------------------------------------------------------------------------------------------------
    def update(self, t, frames):
        """New camera frames (t_avail, stamp, p), robot frame, available at time t."""
        grew = False
        for _, stamp, p in frames:
            f = self.flight
            if f is not None and f.t_hit is not None and stamp > f.t_hit + EDGE_S:
                if self.next_frames and stamp - self.next_frames[-1][0] > GAP_S:
                    self.next_frames = []
                self.next_frames.append((stamp, p))
            else:
                self.frames.append((stamp, p))
                grew = True
        if self.flight is None:
            if self.frames:            # the first fall: fit once FIRST_MIN frames show the ball 1 cm below its top
                top = max(p[2] for _, p in self.frames)
                falling = [(s, p) for s, p in self.frames if p[2] < top - 0.01]
                if len(falling) >= FIRST_MIN:
                    self.frames = falling
                    self.flight = f = self.fit(falling)
                    b0 = f.b(t + self.look)
                    if self.cfg.ease_first and b0 > 0.01:
                        self.ease = (t + self.look, min(1.0, max(0.0, (self.cfg.z_nom - self.z_start) / b0)))
                        self.blend = (t, self.z_start - self.z_raw(t))       # what the clamp on alpha leaves
            return
        if grew:
            self.flight = self.fit(self.frames)
        if len(self.next_frames) >= ARC_MIN:
            z_old = self.z(t)
            old, new = self.flight, self.fit(self.next_frames)
            # the old flight stays as the rejoin's start if the new one was launched from its contact
            t0 = new.t_launch()
            self.prev = old if old.t_hit is not None and t0 is not None and abs(t0 - old.t_hit) < 0.05 else None
            self.flight, self.frames, self.next_frames = new, self.next_frames, []
            self.ease = None
            self.blend = (t, z_old - self.z_raw(t))

    # -- output -------------------------------------------------------------------------------------------------
    @property
    def z_impact(self):
        """The face's height offset at impact (as Stroke.z_impact)."""
        return self.cfg.z_nom

    def z_raw(self, t):
        """Mirror height offset from the working point at time t, without the takeover blend. Not a pure lookup:
        it logs each predicted contact the command passes and extends the chain of predicted rebounds, so call it
        (through z) once per control tick, in time order."""
        if self.flight is None:
            return self.z_start
        tau = t + self.look
        prev, f = self.prev, self.flight
        for _ in range(MAX_CHAIN):
            if f.t_hit is None or tau <= f.t_hit:
                break
            self.note_contact(t, f)
            prev, f = f, self.rebound(f)
            if f is None:                       # ball at rest on the paddle
                return self.cfg.z_nom
        if f is self.flight and self.ease is not None:
            return self.cfg.z_nom - self.eased_alpha(f, tau) * f.b(tau)
        return self.cfg.z_nom + self.turn(prev, f, tau)

    def eased_alpha(self, f, tau):
        """First fall: alpha from its start value to f.alpha, smoothstep in look-ahead time, done at the contact."""
        tau0, a_s = self.ease
        if f.t_hit is None or f.t_hit - tau0 < 0.02:
            return f.alpha
        x = min(1.0, max(0.0, (tau - tau0) / (f.t_hit - tau0)))
        return a_s + (f.alpha - a_s) * x * x * (3 - 2 * x)

    def turn(self, prev, f, tau):
        """Paddle offset from z_nom at look-ahead time tau, during flight f (prev: the flight before it): the
        mirror of f, except between prev's contact and the rejoin point (see the module docstring)."""
        if prev is None or f.t_hit is None:
            return -f.alpha * f.b(tau)
        t_c = prev.t_hit
        t_j = t_c + self.cfg.rejoin_frac * (f.t_hit - t_c)
        t_1 = t_c + self.hold if t_c + self.hold < t_j - 0.02 else t_c
        if tau <= t_1:
            return -prev.alpha * prev.b(tau)
        if tau >= t_j:
            return -f.alpha * f.b(tau)
        z0, v0 = -prev.alpha * prev.b(t_1), -prev.alpha * prev.db(t_1)
        z1, v1 = -f.alpha * f.b(t_j), -f.alpha * f.db(t_j)
        w = t_j - t_1
        x = (tau - t_1) / w
        h00, h10, h01, h11 = 2 * x**3 - 3 * x**2 + 1, x**3 - 2 * x**2 + x, -2 * x**3 + 3 * x**2, x**3 - x**2
        return h00 * z0 + h10 * w * v0 + h01 * z1 + h11 * w * v1

    def z(self, t):
        """The command: z_raw plus what is left of a takeover's blend (which it ends once blended out)."""
        z = self.z_raw(t)
        if self.blend is not None:
            t0, off = self.blend
            s = (t - t0) / self.cfg.blend if self.cfg.blend > 0 else 1.0
            if s >= 1:
                self.blend = None
            else:
                z += off * (1 - s * s * (3 - 2 * s))
        return z

    def note_contact(self, t, f):
        """Log the first time the command passes a predicted contact (later refits move it by far less)."""
        if not self.log or f.t_hit > self.log[-1]["t_hit"] + 0.03:
            self.log.append({"t": t, "t_hit": f.t_hit, "alpha": f.alpha, "h": f.h, "v_in": f.v_hit(),
                             "fitted": f.fitted})
