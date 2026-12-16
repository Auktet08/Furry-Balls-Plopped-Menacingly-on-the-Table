"""The fast vertical loop: the mirror law. Runs every control tick.

    face height  z = z_nom - alpha * b(t + tau)

z_nom is the face's nominal height, b the ball's height above the contact height (BallPredictor), predicted one
assumed arm lag tau ahead. The paddle sinks while the ball rises, is lowest at the ball's apex and rises while it
falls, so the two meet at z_nom with the paddle moving up at alpha times the ball's speed. Camera latency needs no
allowance of its own: the fit runs on capture stamps and is evaluated at t + tau.

alpha is set once per flight from the flight's apex (Buehler, Koditschek and Kindlmann's mirror law):

    alpha = clip(alpha_0 + k_E (h_target - h_apex), 0, alpha_max)

Owns (single writer):  alpha, z_cmd, the refit blend (z_prev_curve, t_refit), the post-contact hold
                       (contact_hold_until, hold_vz, the bounce it was armed for) and the first-fall ease.
Read by:               the control loop (z_cmd).

Three smoothing pieces, from the design notes:
  first-fall ease  on the first fall after a release the mirror term is scaled by s(t), 0 -> 1 (smoothstep) from the
                   first fit to the predicted contact, so the paddle doesn't jump when the first fit arrives
  contact hold     after the predicted contact the paddle keeps rising at alpha x the ball's speed for hold_share x
                   tau, so the arm's own smoothing can't turn it round before the ball arrives
  refit blend      each refit (or new bounce) snapshots the current command; the next T_b seconds blend from that
                   snapshot to the new raw command, so a refit never steps the command
"""

from sim.geometry import clip, smoothstep


class MirrorLaw:
    def __init__(self, cfg, z_nom):
        """cfg: MirrorConfig; z_nom: the face's nominal height (base frame z, m)."""
        self.cfg = cfg
        self.z_nom = z_nom
        self.tau_lag = cfg.tau_lag
        self.reset()

    def reset(self):
        self.alpha = self.cfg.alpha_0
        self.z_cmd = self.z_nom           # the face height this law commands, base frame z, m
        self.z_prev_curve = self.z_nom    # the command when the last refit came in (the blend starts from it)
        self.t_refit = -1e9
        self.contact_hold_until = -1e9
        self.hold_vz = 0.0                # upward face speed during the post-contact hold, m/s
        self.hold_armed_bounce = None     # the bounce_idx whose contact the hold was started for
        self.first_fall_t0 = None         # when the first fall's first fit arrived (start of the ease)
        self._dt_hint = 0.004             # the latest tick's dt (the contact detector's window)

    # -- events from the control loop -----------------------------------------------------------------------------
    def on_refit(self, t_now):
        """A refit or a new bounce: blend from the current command over T_b."""
        self.z_prev_curve = self.z_cmd
        self.t_refit = t_now

    def update_energy_gain(self, apex_height):
        """Once per flight, at the apex commitment: alpha from the flight's apex above the contact height."""
        c = self.cfg
        self.alpha = clip(c.alpha_0 + c.energy_gain * (c.h_target - apex_height), 0.0, c.alpha_max)

    # -- every tick -------------------------------------------------------------------------------------------------
    def step(self, t_now, dt, predictor):
        """-> the commanded face height for this tick (base frame z, m)."""
        lookahead = predictor.eval_lookahead(t_now, self.tau_lag)
        flight = predictor.predict_flight()
        if lookahead is None or flight is None:
            return self.z_cmd
        b_ahead, vb_ahead = lookahead
        self._dt_hint = dt

        # 1. Post-contact hold: once per bounce, at the first tick past the predicted contact, keep the paddle
        #    rising briefly so the arm's internal filter doesn't reverse it early.
        if self._contact_just_passed(t_now, flight) and vb_ahead < 0:
            self.contact_hold_until = flight.t_impact + self.cfg.hold_share * self.tau_lag
            self.hold_vz = self.alpha * abs(vb_ahead)
            self.hold_armed_bounce = flight.bounce_idx

        # 2. Raw vertical target.
        if t_now < self.contact_hold_until:
            z_raw = self.z_cmd + self.hold_vz * dt                     # keep rising through the physical impact
        else:
            s = self._first_fall_ease(t_now, flight)
            z_raw = self.z_nom - s * self.alpha * b_ahead

        # 3. Refit blend (also smooths the rejoin after the contact hold).
        w = clip((t_now - self.t_refit) / self.cfg.refit_blend_s, 0.0, 1.0)
        self.z_cmd = (1.0 - w) * self.z_prev_curve + w * z_raw
        return self.z_cmd

    # -- internals ----------------------------------------------------------------------------------------------------
    def _contact_just_passed(self, t_now, flight):
        """True on the first tick at or after the predicted contact of the current arc (once per arc's bounce). The
        window is one tick wide (two for safety against a refit nudging t_impact), as in the design notes'
        |t_now - t_imp| <= dt."""
        if flight.t_impact is None or self.hold_armed_bounce == flight.bounce_idx:
            return False
        return 0.0 <= t_now - flight.t_impact <= 2 * self._dt_hint

    def _first_fall_ease(self, t_now, flight):
        """s(t) in [0, 1]: 1 except on the first fall (bounce 0), where it eases in from the first fit to the
        command's contact (the predicted impact less the look-ahead)."""
        if not self.cfg.first_fall_ease or flight.bounce_idx != 0 or flight.t_impact is None:
            return 1.0
        if self.first_fall_t0 is None:
            self.first_fall_t0 = t_now
        t_contact_cmd = flight.t_impact - self.tau_lag
        span = t_contact_cmd - self.first_fall_t0
        if span < 0.02:                   # too little time left to ease: plain mirror
            return 1.0
        return smoothstep((t_now - self.first_fall_t0) / span)
