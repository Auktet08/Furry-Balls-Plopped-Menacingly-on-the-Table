import json
import math
from pathlib import Path

import numpy as np
import pytest

from sim.tests.arms import tuned
from sim.config import CameraConfig, MirrorConfig, RunConfig
from sim.mirror import Mirror
from sim.stroke import design
from sim.world import run_episode

G = 9.81
FACE_Z, R = 0.30, 0.02
PERFECT_CAMERA = dict(jitter=0.0, late_frac=0.0, alias_frac=0.0, noise=0.0, latency=0.0)
RHYTHM_50 = Path(__file__).resolve().parents[1] / "results/20261214-013027-hande-dropset-nominal-logs"


def held_then_dropped(m, h, until, dt=1 / 120):
    """Frames of a ball held with its bottom h above z_nom, released at t = 0 (no drag), fed to the mirror as
    they are exposed."""
    for t in np.arange(-0.1, until, dt):
        s = max(t, 0.0)
        p = np.array([0.0, 0.85, FACE_Z + R + h - 0.5 * G * s * s])
        m.update(t, [(t, t, p)])


def test_command_is_z_nom_when_the_predicted_ball_is_there_and_lowest_at_the_predicted_apex():
    """The plain law (no hold, no rejoin): the paddle mirrors the ball through the contact and the rebound."""
    look = 0.04
    m = Mirror(MirrorConfig(hold_share=0.0, rejoin_frac=0.0), design(0.25, 0.85, -G / 2, cd=0.0), FACE_Z, R, G,
               look, 0.85)
    held_then_dropped(m, 0.25, 0.12)
    t_hit = math.sqrt(2 * 0.25 / G)
    assert m.flight.t_hit == pytest.approx(t_hit, abs=1e-9)
    assert m.z(t_hit - look) == pytest.approx(0.0, abs=1e-9)
    ts = np.arange(t_hit - look - 0.1, t_hit - look, 0.001)
    assert all(m.z(t) < 0 for t in ts)                          # paddle below z_nom while the ball is above it
    # after the contact: the predicted rebound; the paddle is lowest when the ball is predicted at its apex
    f = m.flight
    v_out = (0.85 + 1.85 * f.alpha) * math.sqrt(2 * G * 0.25)
    ts = np.arange(t_hit - look, t_hit - look + 0.5, 0.0001)
    z = np.array([m.z(t) for t in ts])
    assert ts[np.argmin(z)] + look == pytest.approx(t_hit + v_out / G, abs=2e-4)
    assert z.min() == pytest.approx(-m.alpha(v_out ** 2 / (2 * G)) * v_out ** 2 / (2 * G), abs=1e-6)


def test_after_a_contact_the_paddle_keeps_rising_then_joins_the_rebound_mirror_smoothly():
    look = 0.04
    m = Mirror(MirrorConfig(), design(0.25, 0.85, -G / 2, cd=0.0), FACE_Z, R, G, look, 0.85)
    held_then_dropped(m, 0.25, 0.12)
    f = m.flight
    t_hit, nxt = f.t_hit, m.rebound(f)
    hold, t_j = 0.5 * look, t_hit + 0.75 * (nxt.t_hit - t_hit)
    taus = np.arange(t_hit - 0.05, nxt.t_hit, 0.0001)
    z = np.array([m.z(tau - look) for tau in taus])
    on_hold = (taus > t_hit) & (taus <= t_hit + hold)
    assert np.allclose(z[on_hold], [-f.alpha * f.b(tau) for tau in taus[on_hold]])   # incoming mirror, continued
    assert np.all(z[on_hold] > 0) and np.all(np.diff(z[on_hold]) > 0)                  # above z_nom and rising
    after = taus >= t_j
    assert np.allclose(z[after], [-nxt.alpha * nxt.b(tau) for tau in taus[after]])   # back on the rebound's mirror
    v = np.diff(z) / 0.0001
    assert np.abs(np.diff(z)).max() < 0.0001 and np.abs(np.diff(v)).max() < 0.01      # no step in height or speed


def plain_mirror(look=0.04, **cfg):
    return Mirror(MirrorConfig(**cfg), design(0.25, 0.85, -G / 2, cd=0.0), FACE_Z, R, G, look, 0.85)


def drive(m, frames, t_start, t_end, dt=0.001):
    """Run the mirror as the run loop does: each control tick, the frames exposed by then (stamp, ball-bottom height
    above z_nom), then the command."""
    frames = sorted(frames)
    ts, zs, i = np.arange(t_start, t_end, dt), [], 0
    for t in ts:
        new = []
        while i < len(frames) and frames[i][0] <= t:
            s, b = frames[i]
            new.append((s, s, np.array([0.0, 0.85, m.z_ball0 + b])))
            i += 1
        m.update(t, new)
        zs.append(m.z(t))
    return ts, np.array(zs)


def test_a_bounce_hidden_end_to_end_is_followed_on_the_chain_of_predicted_rebounds():
    look = 0.04
    m = plain_mirror(look)
    t_hit = math.sqrt(2 * 0.25 / G)
    seen = [(t, 0.25 - 0.5 * G * max(t, 0.0) ** 2) for t in np.arange(-0.1, t_hit - 0.084, 1 / 120)]
    ts, z = drive(m, seen, -0.1, t_hit + 0.85 - look)                 # never sees the ball after the first fall
    f = m.flight
    f1, f2 = f.next, f.next.next
    assert [e["t_hit"] for e in m.log] == pytest.approx([f.t_hit, f1.t_hit])
    assert [e["fitted"] for e in m.log] == [True, False]
    for prev, nxt in ((f, f1), (f1, f2)):                            # each rebound's mirror, once rejoined
        tau = ts + look
        on = (tau > prev.t_hit + 0.76 * (nxt.t_hit - prev.t_hit)) & (tau < min(nxt.t_hit, tau[-1]) - 0.001)
        assert on.sum() > 50
        assert np.allclose(z[on], [-nxt.alpha * nxt.b(x) for x in tau[on]], atol=1e-12)


def test_after_a_hidden_low_bounce_the_next_seen_flight_takes_over_without_a_step():
    """Two frames of a low bounce, its contact hidden, then the flight after it: the gap starts the next flight over,
    the new fit (not launched from the old predicted contact) takes over alone, and the blend keeps the command
    smooth."""
    look, v1, v2 = 0.04, 0.7, 2.0
    m = plain_mirror(look)
    t_hit = math.sqrt(2 * 0.25 / G)
    t2 = t_hit + 2 * v1 / G                                          # the low bounce's contact

    def b(t):
        if t < t_hit:
            return 0.25 - 0.5 * G * max(t, 0.0) ** 2
        s, v = (t - t_hit, v1) if t < t2 else (t - t2, v2)
        return v * s - 0.5 * G * s * s

    stamps = [t for t in np.arange(-0.1, t2 + 0.3, 1 / 120) if t < t_hit - 0.084 or t > t2 + 0.084]
    stamps += [t_hit + 0.060, t_hit + 0.068]
    ts, z = drive(m, [(s, b(s)) for s in stamps], -0.1, t2 + 0.3)
    assert m.prev is None
    assert m.flight.t_launch() == pytest.approx(t2, abs=1e-9) and m.flight.v0 > 0
    assert m.blend is None
    assert np.abs(np.diff(z)).max() < 0.001                          # m per 1 ms tick: no step at the takeover


def test_a_predicted_rebound_too_slow_to_leave_is_a_ball_at_rest_at_z_nom():
    look = 0.04
    m = plain_mirror(look, alpha0=0.02, energy_gain=0.0, e_assumed=0.0, ease_first=False)
    held_then_dropped(m, 0.25, 0.12)
    f = m.flight
    assert m.rebound(f) is None                                     # 0.02 x 2.2 m/s is under REST_V
    ts = np.arange(0.12, f.t_hit + 0.3, 0.002)
    z = np.array([m.z(t) for t in ts])
    after = ts + look > f.t_hit
    assert np.all(z[after] == 0.0) and np.all(z[~after] < 0.0)


def test_the_lag_error_moves_the_look_ahead():
    a, b = plain_mirror(0.04, ease_first=False), plain_mirror(0.04, ease_first=False, lag_err=0.01)
    for m in (a, b):
        held_then_dropped(m, 0.25, 0.12)
    assert b.look == pytest.approx(0.05)
    assert b.z(0.13) == pytest.approx(a.z(0.14), abs=1e-12)


def mirror_run(height=0.25, lag=0.0, duration=10.0, camera=PERFECT_CAMERA, record=False, **mirror):
    c = tuned(duration=duration, strategy="mirror")
    c.controller.stages = [1]
    c.command.lag, c.command.jitter = lag, 0.0
    c.camera = CameraConfig(**camera)
    c.drop.height = height
    for k, v in mirror.items():
        setattr(c.mirror, k, v)
    return run_episode(c, record=record)


def test_a_drop_from_the_target_apex_bounces_there_for_10_s():
    s, _ = mirror_run(0.25)
    assert s["pass"] and s["survival_s"] == pytest.approx(10.0, abs=0.01)
    assert abs(s["apex_last3s"]["min"] - 0.25) < 0.01 and abs(s["apex_last3s"]["max"] - 0.25) < 0.01


def test_the_energy_term_brings_a_low_drop_up_to_the_target():
    """With no energy term only drag pulls a 15 cm drop's bounce toward 25 cm; with it, it is there by bounce 5."""
    _, without = mirror_run(0.15, duration=4.0, energy_gain=0.0)
    _, with_gain = mirror_run(0.15, duration=4.0)
    assert without["apexes"][4]["h"] < 0.23
    assert abs(with_gain["apexes"][4]["h"] - 0.25) < 0.02


def test_at_40_ms_lag_the_paddle_meets_the_ball_at_alpha_times_its_speed():
    s, log = mirror_run(0.25, lag=0.040, duration=4.0)
    ratios = s["mirror"]["impact_speed_ratio"]
    assert len(ratios) >= 6
    assert all(abs(r - 1) < 0.05 for r in ratios[1:]), ratios     # the first impact comes out of the start pose


def test_the_command_does_not_step_across_the_hidden_window_or_the_switch_to_a_new_fit():
    """From 100 ms after the first contact (the mirror's start from rest is a separate step)."""
    s, log, trace = mirror_run(0.25, lag=0.040, duration=4.0, camera={}, record=True)
    assert s["bounces"] >= 6 and sum(r["fitted"] for r in log["mirror"]) >= 4     # new fits took over
    t, z = np.array(trace["z_cmd"]).T
    after = t > log["bounces"][0]["t"] + 0.1
    dz = np.abs(np.diff(z))[after[1:]]
    assert dz.max() < 0.002                                     # under 1 m/s from tick to tick: no step
    clamps = np.array(trace["clamps"])
    assert clamps[after][-1] == clamps[after][0]                # the command path's clamps never act


def test_the_rhythm_reproduces_the_second_pass_drop_set():
    """The first 10 of the 50 nominal drops, run with strategy "rhythm", give the stored second-pass summaries."""
    from sim import sweep
    from sim.run import _np
    base = RunConfig.load(RHYTHM_50 / "base_config.json")
    assert base.strategy == "rhythm"                            # saved before the mirror law
    stored = json.loads((RHYTHM_50 / "runs.json").read_text())
    drops = sweep.drop_set(base, 50, 0)[:10]
    got = sweep.run_many(drops)
    for d, s, rec in zip(drops, got, stored):
        s = json.loads(json.dumps(s, default=_np))
        s["envelope"].pop("tcp_over_speed_probe_share")         # reported since that run
        s["envelope"]["min_margin"].pop("limits_deg")             # reported since the Lite 6
        assert d.seed == rec["seed"] and s == rec["summary"]


@pytest.mark.parametrize("h", [0.15, 0.45])
def test_the_first_fall_eases_from_the_start_pose_without_a_jump(h):
    look = 0.04
    des = design(0.25, 0.85, -G / 2, cd=0.0)
    m = Mirror(MirrorConfig(), des, FACE_Z, R, G, look, 0.85)
    jump = Mirror(MirrorConfig(ease_first=False), des, FACE_Z, R, G, look, 0.85)
    for mm in (m, jump):
        t = -0.1
        while mm.flight is None:                               # feed frames until the first fit
            s = max(t, 0.0)
            mm.update(t, [(t, t, np.array([0.0, 0.85, FACE_Z + R + h - 0.5 * G * s * s]))])
            t += 1 / 120
    t_fit = t - 1 / 120
    assert m.z(t_fit) == pytest.approx(m.z_start, abs=1e-9)                 # no jump at the first fit
    assert abs(jump.z(t_fit) - jump.z_start) > 0.005                          # without the ease: a jump
    f = m.flight
    dz = (m.z(f.t_hit - look) - m.z(f.t_hit - look - 1e-5)) / 1e-5
    assert dz == pytest.approx(f.alpha * f.v_hit(), rel=1e-3, abs=1e-6)      # full alpha at the contact
