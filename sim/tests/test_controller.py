import math

import numpy as np
import pytest

from sim.tests.arms import tuned
from sim.config import CameraConfig, ControllerConfig, RunConfig
from sim.controller import Controller, predict_impact
from sim.stroke import Stroke, design
from sim.world import run_episode

G = 9.81
FACE = np.array([0.0, 0.55, 0.30])


def make(stages, **kw):
    des = design(0.25, 0.85, -G / 2, cd=0.0)
    st = Stroke(des, ramp=0.0)
    cfg = ControllerConfig(stages=stages, **kw)
    return Controller(cfg, st, FACE, 0.02, G, lag=0.04, stages=stages, level_first=bool(cfg.level_first)), st, des


def test_reflection_tilt():
    c, _, des = make([1, 3])
    n = c.reflection_normal([0.1, 0.0, -2.2])
    tilt = math.degrees(math.atan2(-n[0], n[2]))          # positive: normal tilted toward -x
    assert tilt == pytest.approx(math.degrees(math.atan(0.1 / (2.2 + des.v_out))), abs=0.01)
    assert abs(n[1]) < 1e-12
    big = c.reflection_normal([2.0, 0.0, -2.2])          # clamped at 6 deg
    assert math.degrees(math.acos(big[2])) == pytest.approx(6.0, abs=1e-6)


def frames_hitting(t_hit, z_hit, x_hit=0.0, t_from=None, n=12, dt=1 / 120, vx=0.0):
    """Frames of a ball falling onto z_hit at t_hit (fixed g), ending 0.15 s before the hit."""
    t_from = t_hit - 0.15 - n * dt if t_from is None else t_from
    out = []
    for k in range(n):
        s = t_from + k * dt
        tau = s - t_hit
        out.append((s, s, np.array([FACE[0] + x_hit + vx * tau, FACE[1], z_hit - 2.2 * tau - 0.5 * G * tau * tau])))
    return out


def test_prediction_recovers_a_parabola():
    fr = frames_hitting(1.0, 0.35)
    t, xy, v = predict_impact([f[1] for f in fr], [f[2] for f in fr], 0.35, G)
    assert t == pytest.approx(1.0, abs=1e-9)
    assert v[2] == pytest.approx(-2.2, abs=1e-9)


def designed_impact_time(st, des, k=5):
    """A time when the paddle (controller's model) is at its impact phase."""
    return (des.theta - st.lag_phase - st.phase0 + 2 * math.pi * k) / des.omega


def test_stage5_late_ball_shifts_the_stroke_and_the_rhythm_resumes():
    """A ball 60 ms late against the rhythm: that bounce's stroke is timed from the prediction."""
    c, st, des = make([1, 5], shift_rate_max=10.0)
    st.lag_phase = -0.5
    t_on = designed_impact_time(st, des)
    t_hit = t_on + 0.060
    fr = frames_hitting(t_hit, c.impact_height())
    t_commit = fr[-1][0] + 0.001
    c.update(t_commit, fr, [{"type": "apex", "t": t_commit}])
    assert len(c.commits) == 1 and c.commits[0]["fallback"]
    assert c.commits[0]["timing_err_pred_ms"] == pytest.approx(-60.0, abs=0.5)    # paddle 60 ms early
    # after the shift the paddle reaches its impact phase at the predicted (late) impact
    assert math.remainder(st.cmd_phase(t_hit) + st.lag_phase - des.theta, 2 * math.pi) == pytest.approx(0, abs=1e-6)
    # next bounce, back in phase within the band: only a trim (timing_gain of the error)
    t_on2 = t_hit + 3 * des.period
    t_hit2 = t_on2 + 0.010
    c.update(t_hit + 0.3, [], [{"type": "impact", "t": t_hit, "dxy": None}])
    fr2 = frames_hitting(t_hit2, c.impact_height())
    shift_before = st.shift_at(t_hit2)
    c.update(fr2[-1][0] + 0.001, fr2, [{"type": "apex", "t": fr2[-1][0]}])
    assert not c.commits[-1]["fallback"]
    err2 = c.commits[-1]["timing_err_pred_ms"] / 1000 * des.omega
    assert st.shift_at(t_hit2 + 1) - shift_before == pytest.approx(0.3 * err2, abs=1e-9)


def test_with_only_stage_1_the_output_is_the_open_loop_stroke():
    c, st, des = make([1])
    ref = Stroke(des, ramp=0.0)
    fr = frames_hitting(1.0, c.impact_height(), x_hit=0.03)
    for k, f in enumerate(fr):
        c.update(f[0], [f], [{"type": "apex", "t": f[0]}] if k == 8 else [])
    for t in np.arange(0.0, 2.0, 0.002):
        p, n = c.target(t)
        assert p[2] == FACE[2] + ref.z(t) and p[0] == FACE[0] and p[1] == FACE[1]
        assert np.array_equal(n, [0, 0, 1])
    assert c.commits == []


def perfect(stages, tilt_deg=(0.0, 0.0), seconds=8.0, strategy="rhythm"):
    c = tuned(duration=seconds, strategy=strategy)
    c.camera = CameraConfig(jitter=0.0, late_frac=0.0, alias_frac=0.0, noise=0.0)
    c.controller.stages = stages
    c.drop.tilt_bias_deg = list(tilt_deg)
    return c


def test_trims_change_only_at_commit_points(monkeypatch):
    import sim.controller as ctl
    seen = []
    orig = ctl.Controller.target

    def spy(self, t):
        out = orig(self, t)
        goal = None if self.tilt_move is None else tuple(self.tilt_move[3])
        seen.append((t, goal, self.stroke._ramp_to, len(self.commits)))
        return out
    monkeypatch.setattr(ctl.Controller, "target", spy)
    run_episode(perfect([1, 2, 3, 4, 5], seconds=3.0))
    changes = 0
    for a, b in zip(seen, seen[1:]):
        if (a[1], a[2]) != (b[1], b[2]):
            changes += 1
            assert b[3] == a[3] + 1                       # a new commitment happened on this tick
    assert changes > 3


def test_stage4_removes_a_constant_drift():
    """A TCP tilt error makes the ball drift a few mm per bounce under stages 1-3; the integral term removes it."""
    def drifts(stages):
        _, log = run_episode(perfect(stages, tilt_deg=(0.0, 0.15)))
        b = log["bounces"]
        return [np.linalg.norm(np.subtract(b[i + 1]["p"][:2], b[i]["p"][:2])) for i in range(len(b) - 1)]
    d3, d4 = drifts([1, 2, 3, 5]), drifts([1, 2, 3, 4, 5])
    assert np.mean(d3[-8:]) > 0.003
    assert np.mean(d4[-8:]) < 0.001


def after_impact(c, t_imp=1.0):
    c.update(t_imp, [], [{"type": "impact", "t": t_imp, "dxy": None}])


def test_a_commit_attempt_with_too_few_frames_is_counted():
    c, _, _ = make([1, 2, 3, 4, 5])
    after_impact(c)
    fr = frames_hitting(1.45, c.impact_height(), t_from=1.05, n=4)
    c.update(fr[-1][0] + 0.001, fr, [{"type": "apex", "t": fr[-1][0]}])
    assert c.commits == []
    assert [(k["reason"], k["n_frames"]) for k in c.skips] == [("too few frames", 4)]


def test_a_commit_attempt_without_a_usable_fit_is_counted():
    c, _, _ = make([1, 2, 3, 4, 5])
    after_impact(c)
    fr = frames_hitting(1.2, c.impact_height(), t_from=1.25, n=6)     # already below the impact height
    c.update(fr[-1][0] + 0.001, fr, [{"type": "apex", "t": fr[-1][0]}])
    assert c.commits == []
    assert [(k["reason"], k["n_frames"]) for k in c.skips] == [("no fit", 6)]


@pytest.mark.parametrize("vx, clamped", [(0.1, False), (1.0, True)])
def test_commitments_record_whether_the_tilt_sat_at_its_clamp(vx, clamped):
    c, _, _ = make([1, 3])
    after_impact(c)
    fr = frames_hitting(1.45, c.impact_height(), t_from=1.05, n=8, vx=vx)
    c.update(fr[-1][0] + 0.001, fr, [{"type": "apex", "t": fr[-1][0]}])
    assert len(c.commits) == 1 and c.commits[0]["tilt_clamped"] is clamped
    assert (c.commits[0]["tilt_deg"] == pytest.approx(6.0)) is clamped



def mirror_controller(stages, **kw):
    from sim.config import MirrorConfig
    from sim.mirror import Mirror
    des = design(0.25, 0.85, -G / 2, cd=0.0)
    m = Mirror(MirrorConfig(), des, FACE[2], 0.02, G, 0.04, 0.85)
    cfg = ControllerConfig(stages=stages, **kw)
    return Controller(cfg, m, FACE, 0.02, G, lag=0.04, stages=stages, level_first=bool(cfg.level_first)), m


def test_on_the_mirror_with_only_stage_1_the_output_is_the_mirror():
    """Stage switches don't leak: with stages 2-4 off the paddle only mirrors, level and on the working point."""
    c, m = mirror_controller([1])
    _, ref = mirror_controller([1])
    fr = frames_hitting(1.0, c.impact_height(), x_hit=0.03)
    for k, f in enumerate(fr):
        evs = [{"type": "apex", "t": f[0]}] if k == 8 else []
        m.update(f[0], [f])
        ref.update(f[0], [f])
        c.update(f[0], [f], evs)
    for t in np.arange(fr[-1][0], 2.0, 0.002):
        p, n = c.target(t)
        assert p[2] == FACE[2] + ref.z(t) and p[0] == FACE[0] and p[1] == FACE[1]
        assert np.array_equal(n, [0, 0, 1])
    assert c.commits == []


def off_centre_on_a_tilted_face():
    c = perfect([1, 2, 3, 4], tilt_deg=(0.0, 1.0), seconds=10.0, strategy="mirror")
    c.drop.dx = 0.020
    return run_episode(c)


def test_on_the_mirror_stages_2_to_4_keep_an_off_centre_drop_on_a_tilted_face_and_stop_its_drift():
    s, log = off_centre_on_a_tilted_face()
    assert s["pass"] and s["survival_s"] == pytest.approx(10.0, abs=0.01)
    last = [b for b in log["bounces"] if b["t"] >= 7.0]
    drift = [np.hypot(*np.subtract(b["p"][:2], a["p"][:2])) for a, b in zip(last, last[1:])]
    assert len(last) >= 5 and np.mean(drift) < 0.001


@pytest.mark.xfail(strict=True, reason="stages 2-4 stop the drift but don't bring the ball back: it drifts ~60 mm "
                   "before the integral has learnt a 1 deg tilt, and the paddle follows only to its 50 mm limit")
def test_on_the_mirror_stages_2_to_4_settle_an_off_centre_drop_within_10_mm_of_the_paddle_centre():
    s, log = off_centre_on_a_tilted_face()
    last = [b for b in log["bounces"] if b["t"] >= 7.0]
    assert max(np.hypot(*b["offset"]) for b in last) < 0.010


def test_with_level_first_the_first_commitment_keeps_the_face_level_and_still_follows():
    """The first commitment after a drop moves the paddle under the ball but doesn't tilt; later ones tilt."""
    def first_commit(level_first):
        c, m = mirror_controller([1, 2, 3, 4], level_first=level_first)
        fr = frames_hitting(1.0, c.impact_height(), x_hit=0.03, vx=0.2, t_from=0.82)   # a fall from its top
        for f in fr:
            m.update(f[0], [f])
            c.update(f[0], [f], [])
        return c.commits[0]
    level, tilted = first_commit(True), first_commit(False)
    assert level["tilt_deg"] == 0.0 and tilted["tilt_deg"] > 1.0
    assert level["xy_goal"] == tilted["xy_goal"] and level["xy_goal"][0] > 0.02
