import math

import numpy as np
import pytest

from sim.camera import Camera, frame_stats_from_take
from sim.config import CameraConfig

G = 9.81
FACE = [0.0, 0.55, 0.30]
R_BALL = 0.02


def bouncing(t, apex=0.25, z0=FACE[2] + R_BALL, vx=0.0):
    """Ball centre bouncing elastically on a still plane (contact when the centre is at z0). -> p, v, t_contact."""
    v0 = math.sqrt(2 * G * apex)
    T = 2 * v0 / G
    t_first = math.sqrt(2 * 0.30 / G)                # dropped from 0.30 m above contact height at t = 0
    if t < t_first:
        return np.array([FACE[0] + vx * t, FACE[1], z0 + 0.30 - G * t * t / 2]), np.array([vx, 0, -G * t]), None
    k = math.floor((t - t_first) / T)
    tc = t_first + k * T
    s = t - tc
    return (np.array([FACE[0] + vx * t, FACE[1], z0 + v0 * s - G * s * s / 2]), np.array([vx, 0, v0 - G * s]), tc)


def stream(cfg, seconds=3.0, seed=0, dt=0.0005, **kw):
    cam = Camera(cfg, FACE, G, np.random.default_rng(seed))
    frames, evs = [], []
    for i in range(int(seconds / dt)):
        t = i * dt
        p, v, tc = bouncing(t, **kw)
        cam.tick(t, p, v, p[2] - R_BALL - FACE[2], tc)
        f, e = cam.poll(t)
        frames += f
        evs += e
    contacts = sorted({bouncing(t)[2] for t in np.arange(0, seconds, 0.01) if bouncing(t)[2] is not None})
    return cam, frames, evs, contacts


def clean(**kw):
    base = dict(jitter=0.0, late_frac=0.0, alias_frac=0.0, noise=0.0, latency=0.0, dropout_window=0.0)
    base.update(kw)
    return CameraConfig(**base)


def test_clean_camera_gives_one_impact_and_apex_per_bounce_on_time():
    _, _, evs, contacts = stream(clean())
    imp = [e for e in evs if e["type"] == "impact"]
    apx = [e for e in evs if e["type"] == "apex"]
    done = [c for c in contacts if c < 3.0 - 0.15]   # impact events need ~50 ms of the rising arc
    assert len(imp) == len(done)
    assert len(apx) >= len(done) - 1
    for e, tc in zip(imp, done):
        assert abs(e["t"] - tc) < 0.002


def test_latency_delays_every_event_and_frame():
    _, frames, evs, _ = stream(clean(latency=0.025))
    assert all(ta - st >= 0.025 - 1e-9 for ta, st, _ in frames)
    stamps = {round(st, 9) for _, st, _ in frames}
    for e in evs:
        assert e["t_avail"] - e["t_emit"] >= 0.025 - 1e-9
        assert round(e["t_emit"], 9) in stamps


def test_calibration_offset_shifts_event_positions():
    _, _, e0, _ = stream(clean())
    _, _, e1, _ = stream(clean(calib_offset=[0.005, 0.0, 0.0]))
    i0 = [e for e in e0 if e["type"] == "impact"]
    i1 = [e for e in e1 if e["type"] == "impact"]
    assert len(i0) == len(i1) > 0
    for a, b in zip(i0, i1):
        # the true camera frame sits 5 mm further along x than the controller believes, so the controller sees
        # the ball 5 mm short along x
        np.testing.assert_allclose(np.subtract(b["p"], a["p"]), [-0.005, 0, 0], atol=1e-6)


def test_short_dropout_still_gives_impacts():
    cam, _, evs, contacts = stream(clean(dropout_window=0.040))
    assert cam.n_hidden > 0
    imp = [e for e in evs if e["type"] == "impact"]
    assert len(imp) == len([c for c in contacts if c < 3.0 - 0.15])


def test_default_dropout_still_gives_impact_and_apex_for_every_bounce():
    cfg = CameraConfig(late_frac=0.0, alias_frac=0.0)        # default 168 ms window, noise, jitter, latency
    cam, _, evs, contacts = stream(cfg, seconds=4.0)
    imp = [e for e in evs if e["type"] == "impact"]
    apx = [e for e in evs if e["type"] == "apex"]
    done = [c for c in contacts if c < 4.0 - 0.25]
    assert cam.n_hidden > 0
    assert len(imp) == len(done)
    assert len(apx) >= len(done)
    for e, tc in zip(imp, done):
        assert abs(e["t"] - tc) < 0.010
        assert e["t_avail"] > tc


def test_noise_fitted_from_the_taped_take_is_sane():
    s = frame_stats_from_take()
    assert 0.3 < s["noise_sigma_mm"] < 2.0
    assert 0.0 < s["late_frac"] < 0.1
