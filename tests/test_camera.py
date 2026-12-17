"""SimCamera: frame timing, latency, the paddle-hidden window, noise and the calibration error."""

import math

import numpy as np
import pytest

from bouncer.bounce.config import CameraConfig
from bouncer.bounce.sim.camera import SimCamera

G = 9.81
FACE = [0.0, 0.40, 0.25]
R_BALL = 0.02
DT = 0.0005


def bouncing(t, apex=0.25, z0=FACE[2] + R_BALL, vx=0.0):
    """Ball centre bouncing elastically on a still plane (contact when the centre is at z0), dropped from 0.30 m
    above contact at t = 0. -> p, v, time of the last contact (None before the first)."""
    v0 = math.sqrt(2 * G * apex)
    T = 2 * v0 / G
    t_first = math.sqrt(2 * 0.30 / G)
    if t < t_first:
        return np.array([FACE[0] + vx * t, FACE[1], z0 + 0.30 - G * t * t / 2]), np.array([vx, 0, -G * t]), None
    k = math.floor((t - t_first) / T)
    tc = t_first + k * T
    s = t - tc
    return np.array([FACE[0] + vx * t, FACE[1], z0 + v0 * s - G * s * s / 2]), np.array([vx, 0, v0 - G * s]), tc


def stream(cfg, seconds=2.0, seed=0, drain_every=0.004):
    """Feed the camera the true ball every physics step; drain it on a control tick. -> camera, [(t_drain, point)]."""
    cam = SimCamera(cfg, FACE, G, np.random.default_rng(seed))
    got = []
    next_drain = 0.0
    for i in range(int(seconds / DT)):
        t = i * DT
        p, v, tc = bouncing(t)
        cam.expose(t, p, v, p[2] - R_BALL - FACE[2], tc)
        if t >= next_drain:
            got += [(t, pt) for pt in cam.drain(t)]
            next_drain += drain_every
    return cam, got


def clean(**kw):
    base = dict(jitter=0.0, late_frac=0.0, alias_frac=0.0, noise=0.0, latency=0.0, dropout_window=0.0)
    base.update(kw)
    return CameraConfig(**base)


def test_clean_camera_reports_the_true_ball_at_its_frame_rate():
    cam, got = stream(clean())
    stamps = np.array([pt.t_cap for _, pt in got])
    assert len(got) == pytest.approx(2.0 * 120, abs=2)
    np.testing.assert_allclose(np.diff(stamps), 1 / 120, atol=1e-9)
    for _, pt in got:
        np.testing.assert_allclose(pt.p, bouncing(pt.t_cap)[0], atol=1e-3)  # frame taken within one physics step


def test_latency_delays_availability_but_not_the_stamp():
    _, got = stream(clean(latency=0.025))
    waits = np.array([t_drain - pt.t_cap for t_drain, pt in got])
    assert waits.min() >= 0.025 - 1e-9 and waits.max() < 0.025 + 0.004 + DT + 1e-9


def test_frames_near_contact_are_hidden():
    cam, got = stream(clean(dropout_window=0.168))
    assert cam.n_hidden > 0
    contacts = {bouncing(t)[2] for t in np.arange(0, 2.0, 0.001)} - {None}
    for _, pt in got:
        assert all(abs(pt.t_cap - tc) >= 0.084 - DT for tc in contacts)


def test_missing_frames_match_the_set_share():
    cam, _ = stream(clean(late_frac=0.2), seconds=5.0)
    total = cam.n_frames + cam.n_missing
    assert cam.n_missing / total == pytest.approx(0.2, abs=0.05)


def test_calibration_offset_shifts_every_point_by_minus_the_offset():
    """The tracker is really mounted 1 cm off from where the vision process believes: points come out 1 cm the
    other way."""
    _, got = stream(clean(calib_offset=[0.01, 0.0, 0.0]))
    for _, pt in got:
        np.testing.assert_allclose(pt.p - bouncing(pt.t_cap)[0], [-0.01, 0, 0], atol=1e-3)


def test_noise_has_the_set_spread():
    _, got = stream(clean(noise=0.002), seconds=4.0)
    err = np.array([pt.p - bouncing(pt.t_cap)[0] for _, pt in got])
    assert err.std() == pytest.approx(0.002, rel=0.15)
