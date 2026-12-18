"""The fast vertical loop: the mirror law. Runs every control tick.

    face height  z = z_nom - alpha * b(t + tau)

z_nom is the face's nominal height, b the ball's height above the contact height, predicted one assumed arm lag tau
ahead. The paddle sinks while the ball rises, is lowest at the ball's apex and rises while it falls, so the two meet
at z_nom with the paddle moving up at alpha times the ball's speed. Camera latency needs no allowance of its own: the
fits run on capture stamps and are evaluated at t + tau.

alpha comes from the flight's apex (Buehler, Koditschek and Kindlmann's mirror law):

    alpha = clip(alpha_0 + k_E (h_target - h_apex), 0, alpha_max)

Owns (single writer):  alpha, z_cmd, the blend (z_prev_curve, t_refit), the post-contact hold, the first-fall ease,
                       and its record of the flight before the current one (for the turn at a contact).
Read by:               the control loop (z_cmd, alpha).

Choices (MirrorConfig), each with the design notes' behaviour first (the defaults are the second of each, which won
on the standard drops; docs/control-and-simulation.md, "Results"):

  bridge     what b is after the current arc's predicted contact, until the new flight has a fit of its own
             "old_arc"  the last fitted arc, extrapolated below the contact plane (the design notes). The command
                        then keeps rising for the ~120 ms the camera needs to see the new flight.
             "rebound"  the predicted rebound: the impact law with e_assumed and the paddle at alpha times the
                        incoming speed, chained if a whole bounce stays hidden
  turn       how the paddle turns round at a contact
             "hold"     after the real contact time the paddle keeps rising at alpha x the ball's speed for
                        hold_share x tau, then the blend takes it to the new curve (the design notes)
             "cubic"    in look-ahead time: the paddle stays on the incoming mirror path for hold_share x tau past the
                        predicted contact, then joins the next flight's mirror path along a cubic (position and speed
                        continuous) at rejoin_frac of that flight
  blend_on   when the command is blended (over refit_blend_s) from where it was to the new curve
             "refit"       every refit and every new bounce (the design notes); a refit every camera frame makes the
                           blend a ~50 ms lag filter on the command
             "new_flight"  only when a new flight's first fit takes over
  alpha_from "apex"  alpha committed once per bounce, at the apex (update_energy_gain; the design notes)
             "fit"   each flight's alpha from its own fitted apex, every tick (the predicted rebound's from its
                     predicted apex), so committing it at the apex never steps the command

First-fall ease (first_fall_from): the paddle waits for a drop at z_start, and on the first fall after a release
alpha eases (smoothstep) from the value that puts the mirror at z_start when the first fit arrives to the flight's
own alpha at the command's contact, so the paddle neither jumps at the first fit nor misses the contact speed.
  first_fall_from "nominal"    z_start = z_nom: alpha starts at 0, so the whole dip comes late in the fall and the
                               face is still on its way back up (or down) when a low drop arrives
                  "apex_pose"  z_start = z_nom - alpha_0 h_target, the mirror's own pose for a ball at the target
                               apex: most drops need little or no ease (the code before the refactor)
"""

import math
from dataclasses import dataclass

from bouncer.bounce.control.ballistics import (
    apex_from_state,
    drop_below_apex,
    fall_speed,
    launch_apex,
    time_from_apex,
    time_to_apex,
)
from bouncer.config import check_choice
from bouncer.geometry import clip, smoothstep

MAX_CHAIN = 20          # predicted rebounds followed at most (a ball hidden for many bounces)
REST_SPEED = 0.05       # m/s; a predicted rebound slower than this is a ball at rest on the paddle
SAME_CONTACT_S = 0.05   # s; a new flight launched this close to the old one's predicted contact started from it


@dataclass(frozen=True)
class VerticalFlight:
    """One flight's vertical motion as the mirror sees it: b(t), the ball's height above the contact height, and the
    alpha the mirror uses during it. b0 and v0 are the height and vertical speed at t0. With kd 0 the flight is the
    parabola b0 + v0 (t - t0) - g/2 (t - t0)^2; with kd > 0 it has quadratic drag (ballistics.py, "Flight with
    drag"), the ball model of a DragArc."""
    t0: float
    b0: float
    v0: float
    g: float
    alpha: float
    kd: float = 0.0                   # drag, 1/m (a = -kd |v| v); 0: gravity alone

    @classmethod
    def from_arc(cls, arc, contact_height, alpha):
        if arc.kd > 0:
            return cls(arc.t_a, arc.z_a - contact_height, 0.0, arc.g, alpha, arc.kd)
        return cls(arc.t0, float(arc.p0[2]) - contact_height, float(arc.v0[2]), arc.g, alpha)

    def _apex(self):
        """With drag: (apex time, apex height above the contact height)."""
        s, d = apex_from_state(self.v0, self.g, self.kd)
        return self.t0 - s, self.b0 + d

    @property
    def apex_height(self):
        if self.kd > 0:
            return self._apex()[1]
        return self.b0 + self.v0 * self.v0 / (2 * self.g)

    def b(self, t):
        if self.kd > 0:
            t_a, h = self._apex()
            return h - drop_below_apex(t - t_a, self.g, self.kd)[0]
        s = t - self.t0
        return self.b0 + self.v0 * s - 0.5 * self.g * s * s

    def db(self, t):
        if self.kd > 0:
            return drop_below_apex(t - self._apex()[0], self.g, self.kd)[1]
        return self.v0 - self.g * (t - self.t0)

    @property
    def t_hit(self):
        """The later time b comes down to 0 (the contact), or None if the flight never reaches the contact height."""
        if self.kd > 0:
            t_a, h = self._apex()
            return None if h < 0 else t_a + time_from_apex(h, self.g, self.kd)
        h = self.apex_height
        return None if h < 0 else self.t0 + (self.v0 + math.sqrt(2 * self.g * h)) / self.g

    @property
    def t_launch(self):
        """The earlier time b is 0 (the contact this flight started from, if it started at the contact height)."""
        if self.kd > 0:
            t_a, h = self._apex()
            return None if h < 0 else t_a - time_to_apex(h, self.g, self.kd)
        h = self.apex_height
        return None if h < 0 else self.t0 + (self.v0 - math.sqrt(2 * self.g * h)) / self.g

    @property
    def speed_at_contact(self):
        if self.kd > 0:
            return fall_speed(max(self.apex_height, 0.0), self.g, self.kd)
        return math.sqrt(2 * self.g * max(self.apex_height, 0.0))


class MirrorLaw:
    def __init__(self, cfg, z_nom):
        """cfg: MirrorConfig; z_nom: the face's nominal height (base frame z, m)."""
        check_choice(cfg, "bridge", ("rebound", "old_arc"))
        check_choice(cfg, "turn", ("cubic", "hold"))
        check_choice(cfg, "blend_on", ("new_flight", "refit"))
        check_choice(cfg, "alpha_from", ("fit", "apex"))
        check_choice(cfg, "first_fall_from", ("nominal", "apex_pose"))
        self.cfg = cfg
        self.z_nom = z_nom
        self.tau_lag = cfg.tau_lag
        # where the paddle waits for a drop (the control loop parks it here)
        self.z_start = z_nom - (cfg.alpha_0 * cfg.h_target if cfg.first_fall_from == "apex_pose" else 0.0)
        self.reset()

    def reset(self):
        self.alpha = self.cfg.alpha_0
        self.z_cmd = self.z_start         # the face height this law commands, base frame z, m
        self.z_prev_curve = self.z_start  # the command when the last blend started
        self.t_refit = -1e9               # when the last blend started
        self.contact_hold_until = -1e9    # turn "hold": the real-time hold's end ...
        self.hold_vz = 0.0                # ... the face's upward speed during it, m/s ...
        self.hold_armed_bounce = None     # ... and the bounce_idx whose contact it was started for
        self.first_fall_t0 = None         # when the first fall's first fit arrived (start of the ease) ...
        self.first_fall_alpha0 = None     # ... and the alpha that matched z_start then
        self.flight_idx = None            # bounce_idx of the predictor's arc as of the last tick
        self.current = None               # that arc's VerticalFlight
        self.previous = None              # the flight before it, if the current one launched from its contact
        self._dt_hint = 0.004             # the latest tick's dt (the hold's contact window)

    # -- events from the control loop -----------------------------------------------------------------------------
    def on_refit(self, t_now):
        """A refit or a new bounce (blend_on "refit": blend from the current command)."""
        if self.cfg.blend_on == "refit":
            self._start_blend(t_now)

    def update_energy_gain(self, apex_height):
        """Once per flight, at the apex commitment: alpha from the flight's apex above the contact height."""
        self.alpha = self.alpha_for(apex_height)

    def alpha_for(self, apex_height):
        c = self.cfg
        return clip(c.alpha_0 + c.energy_gain * (c.h_target - apex_height), 0.0, c.alpha_max)

    # -- every tick -------------------------------------------------------------------------------------------------
    def step(self, t_now, dt, predictor):
        """-> the commanded face height for this tick (base frame z, m)."""
        flight = predictor.predict_flight()
        if predictor.arc is None or flight is None:
            return self.z_cmd
        self._dt_hint = dt
        self._follow_flight(t_now, predictor, flight)
        z_raw = self._z_raw(t_now, dt, flight)
        w = clip((t_now - self.t_refit) / self.cfg.refit_blend_s, 0.0, 1.0) if self.cfg.refit_blend_s > 0 else 1.0
        self.z_cmd = (1.0 - w) * self.z_prev_curve + w * z_raw
        return self.z_cmd

    # -- internals ----------------------------------------------------------------------------------------------------
    def _start_blend(self, t_now):
        self.z_prev_curve = self.z_cmd
        self.t_refit = t_now

    def _follow_flight(self, t_now, predictor, flight):
        """Keep `current` (the predictor's arc as a VerticalFlight) and, when a new flight's fit takes over,
        `previous` (the one it launched from, for the turn)."""
        alpha = self.alpha
        if self.cfg.alpha_from == "fit":
            alpha = self.alpha_for(predictor.arc.apex_z() - predictor.contact_height)
            self.alpha = alpha
        new = VerticalFlight.from_arc(predictor.arc, predictor.contact_height, alpha)
        if flight.bounce_idx != self.flight_idx:
            old = self.current
            launched_from_old = (old is not None and old.t_hit is not None and new.t_launch is not None
                                 and abs(new.t_launch - old.t_hit) < SAME_CONTACT_S)
            self.previous = old if launched_from_old else None
            if self.flight_idx is not None and self.cfg.blend_on == "new_flight":
                self._start_blend(t_now)
            self.flight_idx = flight.bounce_idx
        self.current = new

    def _z_raw(self, t_now, dt, flight):
        """The mirror's height for this tick before the blend."""
        c = self.cfg
        tau = t_now + self.tau_lag
        previous, f = self.previous, self.current
        if c.bridge == "rebound":
            for _ in range(MAX_CHAIN):
                if f.t_hit is None or tau <= f.t_hit:
                    break
                previous, f = f, self._rebound(f)
                if f is None:                     # predicted to come to rest on the paddle
                    return self.z_nom
        on_current = f is self.current

        if c.turn == "cubic":
            if previous is not None and f.t_hit is not None and previous.t_hit is not None:
                return self.z_nom + self._turn(previous, f, tau)
            alpha = self._first_fall_alpha(t_now, flight, f) if on_current else f.alpha
            return self.z_nom - alpha * f.b(tau)

        # turn "hold" (the design notes): once per bounce, at the first tick past the real predicted contact, keep
        # the paddle rising briefly so the arm's own filter doesn't reverse it early.
        b_ahead, vb_ahead = f.b(tau), f.db(tau)
        if self._contact_just_passed(t_now, flight) and vb_ahead < 0:
            self.contact_hold_until = flight.t_impact + c.hold_share * self.tau_lag
            self.hold_vz = self.alpha * abs(vb_ahead)
            self.hold_armed_bounce = flight.bounce_idx
        if t_now < self.contact_hold_until:
            return self.z_cmd + self.hold_vz * dt
        alpha = self._first_fall_alpha(t_now, flight, f) if on_current else f.alpha
        return self.z_nom - alpha * b_ahead

    def _rebound(self, f):
        """The flight after f's contact by the impact law: e_assumed, the paddle rising at f.alpha x the incoming
        speed. None if the ball would come to rest."""
        e = self.cfg.e_assumed
        v_out = (e + (1 + e) * f.alpha) * f.speed_at_contact
        if v_out < REST_SPEED:
            return None
        return VerticalFlight(f.t_hit, 0.0, v_out, f.g, self.alpha_for(launch_apex(v_out, f.g, f.kd)), f.kd)

    def _turn(self, previous, f, tau):
        """Turn "cubic": the paddle's offset from z_nom at look-ahead time tau during flight f, which launched from
        previous's contact: previous's mirror path until hold_share x tau past the contact, f's mirror path from
        rejoin_frac of f's flight, and a cubic Hermite (position and speed continuous) between."""
        t_c = previous.t_hit
        t_join = t_c + self.cfg.rejoin_frac * (f.t_hit - t_c)
        hold = self.cfg.hold_share * self.tau_lag
        t_hold = t_c + hold if t_c + hold < t_join - 0.02 else t_c
        if tau <= t_hold:
            return -previous.alpha * previous.b(tau)
        if tau >= t_join:
            return -f.alpha * f.b(tau)
        z0, v0 = -previous.alpha * previous.b(t_hold), -previous.alpha * previous.db(t_hold)
        z1, v1 = -f.alpha * f.b(t_join), -f.alpha * f.db(t_join)
        w = t_join - t_hold
        x = (tau - t_hold) / w
        h00, h10, h01, h11 = 2 * x**3 - 3 * x**2 + 1, x**3 - 2 * x**2 + x, -2 * x**3 + 3 * x**2, x**3 - x**2
        return h00 * z0 + h10 * w * v0 + h01 * z1 + h11 * w * v1

    def _contact_just_passed(self, t_now, flight):
        """Turn "hold": true on the first tick at or after the current arc's predicted contact (once per bounce).
        The window is one tick wide (two for safety against a refit nudging t_impact), as the design notes'
        |t_now - t_imp| <= dt."""
        if flight.t_impact is None or self.hold_armed_bounce == flight.bounce_idx:
            return False
        return 0.0 <= t_now - flight.t_impact <= 2 * self._dt_hint

    def _first_fall_alpha(self, t_now, flight, f):
        """f's alpha, eased on the first fall (bounce 0): smoothstep from the alpha that put the mirror at z_start
        when the first fit arrived, to f.alpha at the command's contact (the predicted impact less the look-ahead).
        The impact speed depends only on alpha at the contact, where the ball's height is 0."""
        if not self.cfg.first_fall_ease or flight.bounce_idx != 0 or flight.t_impact is None:
            return f.alpha
        if self.first_fall_t0 is None:
            self.first_fall_t0 = t_now
            b0 = f.b(t_now + self.tau_lag)
            self.first_fall_alpha0 = clip((self.z_nom - self.z_start) / b0, 0.0, 1.0) if b0 > 0.01 else f.alpha
            if self.z_start != self.z_nom:
                self._start_blend(t_now)  # from z_start: covers what the clip on the start alpha leaves
        span = flight.t_impact - self.tau_lag - self.first_fall_t0
        if span < 0.02:                   # too little time left to ease: plain mirror
            return f.alpha
        a0 = self.first_fall_alpha0
        return a0 + (f.alpha - a0) * smoothstep((t_now - self.first_fall_t0) / span)
