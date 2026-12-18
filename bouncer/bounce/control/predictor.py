"""Ball predictor and event extractor: arc fits of the current flight (gravity alone, or with drag when
ControlConfig.ball_drag is set), and the discrete events the controllers act on (a new bounce, the flight's apex and
impact). The fit is the ball filter: with the ballistic model fixed, a least-squares fit of the whole flight is the
estimate a Kalman filter without process noise converges to.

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
the drop) are fitted as a flight. See docs/control-and-simulation.md, "Architecture".
"""

from dataclasses import dataclass

import numpy as np

from bouncer.bounce.control.ballistics import fit_arc, fit_drag_arc, fit_rms

HELD_WINDOW_S = 1.0          # s of points kept while waiting for a release (the hand's recent motion)
RELEASE_TIME_SLACK_S = 0.010  # s; how much later than the ball's last moment near the top the fitted arc may peak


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
    def __init__(self, cfg, contact_height, g, drag=0.0):
        """cfg: PredictorConfig; contact_height: ball-centre z at contact with the nominal face (m); g: gravity the
        fits assume; drag: the drag they assume, kd in a = -kd |v| v (1/m; ControlConfig.ball_drag). 0: fixed-g
        arcs (fit_arc), else arcs with drag (fit_drag_arc). The release test always fits a fixed-g arc: a short
        fall from rest is too slow for drag to show."""
        self.cfg = cfg
        self.contact_height = contact_height
        self.g = g
        self.drag = drag
        self.releases = 0             # releases detected so far: the loop starts a fresh rally when this changes
                                      # (a re-drop after a catch included; reset() never lowers it)
        self.reset()

    def reset(self):
        """Forget the ball (the control loop calls this when the track goes stale; ingest_point when the ball breaks
        from its arc: caught or knocked)."""
        self.arc_points = []          # [(t_cap, p_base)] of the current flight only
        self.arc = None               # the current flight's fitted Arc or DragArc (fit_params in the design notes)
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
        """Collect held points; start bounce 0 once they show a clean free fall. -> refit_happened.

        Release test, on the points of the last HELD_WINDOW_S:
          - at least min_points after the highest one are release_drop or more below it;
          - a fixed-g arc fits those points within release_fit_rms_max, falling;
          - the arc peaks no later than the ball was last near the top (within release_drop / 2 of it): a ball let
            go from rest peaks where it was let go, while a ball lowered by hand peaks (in the fixed-g fit) after it
            left the top. Four points can't tell a quick hand movement from a drop; this catches slow ones.
        Points that fail stay in the window, so the test is tried again with every new point."""
        self.held_points.append((t_cap, p_base))
        while self.held_points and t_cap - self.held_points[0][0] > HELD_WINDOW_S:
            self.held_points.pop(0)
        heights = np.array([p[2] for _, p in self.held_points])
        i_top = int(np.argmax(heights))
        top = heights[i_top]
        drop = self.cfg.release_drop
        falling = [(t, p) for t, p in self.held_points[i_top + 1:] if p[2] < top - drop]
        if len(falling) < self.cfg.min_points:
            return False
        times, points = [t for t, _ in falling], [p for _, p in falling]
        arc = fit_arc(times, points, self.g)
        near_top = [t for (t, _), z in zip(self.held_points, heights) if z >= top - drop / 2]
        if (fit_rms(arc, times, points) > self.cfg.release_fit_rms_max or arc.vz(times[-1]) >= 0
                or arc.apex_time() > near_top[-1] + RELEASE_TIME_SLACK_S):
            return False
        self.in_flight = True
        self.releases += 1
        self.bounce_idx = 0
        self.held_points = []
        self.arc_points = falling
        self._refit()
        return True

    def _detect_rebound(self, t_cap, p_base):
        """True when the point belongs to the next flight: it is stamped after the current arc's predicted contact
        (the ball was falling toward the contact height and is now past it, so it has rebounded), or the ball is
        back above a falling arc by break_distance where that arc is already below the contact height (it met the
        paddle earlier than predicted). A ball caught mid-fall is above the arc too, but there the arc is still above
        the contact height, so _broke_from_arc handles it."""
        f = self.prediction
        if f is None or f.bounce_idx != self.bounce_idx:
            return False              # the arc is still the previous flight's: this flight has begun already
        if f.t_impact is not None and t_cap > f.t_impact:
            return True
        z_arc = self.arc.z(t_cap)
        return t_cap > f.t_apex and z_arc < self.contact_height and p_base[2] - z_arc > self.cfg.break_distance

    def _broke_from_arc(self, t_cap, p_base):
        """True when the point is break_distance or more from where the current flight's own arc puts the ball. (Right
        after a rebound the arc is still the previous flight's, which the new points are not expected to follow.)"""
        if self.arc is None or self.prediction.bounce_idx != self.bounce_idx:
            return False
        return np.linalg.norm(p_base - self.arc.position(t_cap)) > self.cfg.break_distance

    def _refit(self):
        """Fit the current flight's points and work out its FlightPrediction."""
        times = [t for t, _ in self.arc_points]
        points = [p for _, p in self.arc_points]
        arc = fit_drag_arc(times, points, self.g, self.drag) if self.drag > 0 else fit_arc(times, points, self.g)
        t_impact = arc.descending_crossing(self.contact_height)
        self.arc = arc
        self.prediction = FlightPrediction(
            bounce_idx=self.bounce_idx, t_apex=arc.apex_time(), apex_height=arc.apex_z() - self.contact_height,
            t_impact=t_impact,
            p_impact=None if t_impact is None else arc.position(t_impact),
            v_impact=None if t_impact is None else arc.velocity(t_impact))
