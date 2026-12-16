"""Ball predictor and event extractor: fixed-g arc fits of the current flight, and the discrete events the
controllers act on (a new bounce, the flight's apex and impact).

Owns (single writer):  arc_points, arc, bounce_idx, and the release detector's state.
Read by:               MirrorLaw (look-ahead height), LateralTiltController (impact point, incoming velocity),
                       the control loop (apex time for the once-per-bounce commitment).

Heights. The controllers think in "height above contact": b = z_ball - contact_height, where contact_height is the
ball-centre height when it touches the face at the face's nominal height. b = 0 is a contact at the nominal face.

The camera loses the ball for up to 168 ms around a contact (the paddle hides it). The predictor bridges that by
evaluating the last fitted arc, not raw points: before the contact the arc runs down to the contact plane, and
after it the old arc stays in use until the new flight has min_points of its own.

Flight lifecycle:

    WAITING_FOR_RELEASE --(ball fell release_drop below its top, clean free-fall fit)--> IN_FLIGHT (bounce 0)
    IN_FLIGHT --(a point stamped after the arc's predicted contact)--> IN_FLIGHT (bounce_idx + 1, points restart)
    IN_FLIGHT --(a point break_distance off the arc before its contact: caught or knocked)--> WAITING_FOR_RELEASE

The release detector is not in the design notes' pseudocode; without it the hand-held ball's points (visible before
the drop) are fitted as a flight. See sim/README.md, "Architecture".
"""

from dataclasses import dataclass

import numpy as np

from sim.ballistics import Arc, fit_arc, fit_rms


@dataclass(frozen=True)
class FlightPrediction:
    """What the current arc says about its flight. Times on the control clock, s; positions base frame, m."""
    bounce_idx: int                   # the flight this arc was fitted to. Right after a rebound the predictor's
                                      # bounce_idx is already one higher while this (old) arc still bridges the gap,
                                      # so a commitment checks the two match before it acts
    t_apex: float                   # when the arc peaks (in the past for a falling ball)
    apex_height: float                # apex above the contact height, m
    t_impact: float | None            # when the arc comes down to the contact height (None: it never does)
    p_impact: np.ndarray | None       # ball centre then
    v_impact: np.ndarray | None       # ball velocity then (incoming, v_z < 0)


class BallPredictor:
    def __init__(self, cfg, contact_height, g):
        """cfg: PredictorConfig; contact_height: ball-centre z at contact with the nominal face (m); g: gravity the
        fits assume."""
        self.cfg = cfg
        self.contact_height = contact_height
        self.g = g
        self.reset()

    def reset(self):
        """Forget everything (the control loop calls this when the track goes stale)."""
        self.arc_points = []          # [(t_cap, p_base)] of the current flight only
        self.arc = None               # the current flight's fitted Arc (fit_params in the design notes)
        self.prediction = None        # FlightPrediction of self.arc, worked out once per refit
        self.bounce_idx = 0           # 0: the first fall after a release; +1 at every detected rebound
        self.in_flight = False        # False: waiting for a release
        self.held_points = []         # points seen while waiting for a release

    # -- input ----------------------------------------------------------------------------------------------------
    def ingest_point(self, t_cap, p_base):
        """One camera point (capture time on the control clock, ball centre in the base frame).
        -> (refit_happened, new_bounce_detected)."""
        p_base = np.asarray(p_base, float)
        if not self.in_flight:
            return self._ingest_while_waiting(t_cap, p_base), False

        new_bounce = self._detect_rebound(t_cap, p_base)
        if new_bounce:
            self.arc_points = []      # the old arc stays in use until the new flight has min_points
            self.bounce_idx += 1
        elif self._broke_from_arc(t_cap, p_base):
            self.reset()              # caught or knocked: wait for the next release
            return self._ingest_while_waiting(t_cap, p_base), False

        self.arc_points.append((t_cap, p_base))
        if len(self.arc_points) < self.cfg.min_points:
            return False, new_bounce
        self._refit()
        return True, new_bounce

    # -- outputs ----------------------------------------------------------------------------------------------------
    @property
    def has_fit(self):
        return self.arc is not None

    def eval_lookahead(self, t_now, tau_lag):
        """Ball height above contact, and its vertical speed, one assumed arm lag ahead: (b, db/dt) at t_now + tau.
        None before the first fit."""
        if self.arc is None:
            return None
        t = t_now + tau_lag
        return self.arc.z(t) - self.contact_height, self.arc.vz(t)

    def predict_flight(self):
        """The current arc's apex and its descending crossing of the contact height (FlightPrediction), or None."""
        return self.prediction

    # -- internals ----------------------------------------------------------------------------------------------------
    def _ingest_while_waiting(self, t_cap, p_base):
        """Collect held points; start bounce 0 once they show a clean free fall. -> refit_happened."""
        raise NotImplementedError

    def _detect_rebound(self, t_cap, p_base):
        """True when the point belongs to the next flight: it is stamped after the current arc's predicted contact
        (the ball was falling toward the contact height and is now past it, so it has rebounded)."""
        raise NotImplementedError

    def _broke_from_arc(self, t_cap, p_base):
        """True when the point is break_distance or more from where the current arc puts the ball."""
        raise NotImplementedError

    def _refit(self):
        """Fit the current flight's points and work out its FlightPrediction."""
        raise NotImplementedError
