"""The simulation's levels (bouncer/bounce/sim/levels.py): what each one sets, that a sweep's drops keep everything
else, and that perfect ball data and the ideal arm are what they say."""

import argparse
import math

import numpy as np
import pytest

from bouncer.bounce.config import RunConfig, add_config_args, config_from_args
from bouncer.bounce.sim.camera import SimCamera
from bouncer.bounce.sim.command_path import CommandPath
from bouncer.bounce.sim.levels import DESCRIPTIONS, IDEAL_ARM, LEVELS, PERFECT_BALL
from bouncer.bounce.sim.sweep import drop_set
from bouncer.config import apply_overrides

G = 9.81
FACE = [0.0, 0.40, 0.25]
DT = 0.0005                # physics step, s


def at_level(name, cfg=None):
    return apply_overrides(cfg if cfg is not None else RunConfig(), LEVELS[name])


def test_every_level_applies_to_a_run_config_and_has_a_description():
    assert list(LEVELS) == list(DESCRIPTIONS) == ["L0", "L1", "L2", "L3", "L4"]
    for name in LEVELS:
        at_level(name)                                   # an unknown field would raise


def test_l3_is_the_standard_drop_set():
    drops = drop_set(RunConfig(), 5, 0)
    assert LEVELS["L3"] == []
    assert [at_level("L3", d.copy()).to_dict() for d in drops] == [d.to_dict() for d in drops]


def test_each_level_adds_one_layer_to_the_one_before():
    assert LEVELS["L0"] == LEVELS["L1"] + IDEAL_ARM          # L1 -> L0: the ideal arm
    assert set(LEVELS["L2"]) < set(LEVELS["L1"])            # L1 -> L2: the camera's timing comes back
    assert LEVELS["L1"] == PERFECT_BALL


def test_on_a_drop_perfect_ball_data_replaces_what_the_draw_set_and_keeps_the_rest():
    for d in drop_set(RunConfig(), 5, 0):
        c = at_level("L1", d.copy())
        cam = c.camera
        assert (cam.noise, cam.jitter, cam.late_frac, cam.alias_frac, cam.dropout_window, cam.latency) == (0,) * 6
        assert cam.calib_offset == [0, 0, 0] and cam.calib_rotvec_deg == [0, 0, 0]
        assert cam.rate == d.camera.rate
        assert c.arm == d.arm and c.drop == d.drop and c.physics == d.physics and c.control == d.control


def test_the_measured_latency_level_changes_only_the_latency():
    for d in drop_set(RunConfig(), 3, 0):
        c = at_level("L4", d.copy())
        assert c.camera.latency == pytest.approx(0.055)
        c.camera.latency = d.camera.latency
        assert c.to_dict() == d.to_dict()


def test_a_perfect_camera_reports_every_frame_at_its_true_position_at_once_even_through_a_contact():
    """A ball falling at 2.2 m/s through the paddle plane (h_above < 0 from half way): nothing hidden, nothing
    late, no offset; a frame's position is the ball's at most one physics step after its stamp."""
    cam = SimCamera(at_level("L1").camera, FACE, G, np.random.default_rng(0))
    v = np.array([0.1, 0.0, -2.2])
    p0 = np.array(FACE) + [0.0, 0.0, 0.10]
    got = []
    for i in range(int(0.1 / DT)):
        t = (i + 1) * DT
        p = p0 + v * t
        cam.expose(t, p, v, p[2] - FACE[2] - 0.05, None)
        got += [(t, pt) for pt in cam.drain(t)]
    assert cam.n_hidden == 0 and cam.n_missing == 0
    assert len(got) == pytest.approx(0.1 * 120, abs=1)
    for t_drain, pt in got:
        assert t_drain - pt.t_cap < DT + 1e-12                            # available at once
        lead = (pt.p - (p0 + v * pt.t_cap)) @ v / (v @ v)                  # how far ahead of its stamp, s
        assert -1e-9 <= lead <= DT + 1e-9
        np.testing.assert_allclose(np.cross(pt.p - (p0 + v * pt.t_cap), v), 0, atol=1e-9)   # on the true path


def test_the_ideal_arm_follows_its_targets_at_once_and_the_mirror_knows_it():
    cfg = at_level("L0")
    assert cfg.control.mirror.tau_lag == 0
    cp = CommandPath(cfg.arm, cfg.control.dt, np.zeros(6))
    t = np.arange(1, 200) * cfg.control.dt
    targets = 0.3 * np.sin(2 * math.pi * 6 * t)[:, None] * np.ones(6)    # ~430 rad/s^2: far past the Lite 6's 20
    for u in targets:
        q, _ = cp.step(u)
        np.testing.assert_allclose(q, u, atol=1e-12)
    assert cp.clamps == 0


def test_a_level_goes_on_before_set_so_set_has_the_last_word():
    ap = argparse.ArgumentParser()
    add_config_args(ap)
    cfg = config_from_args(ap.parse_args(["--set", "camera.latency=0.03"]), LEVELS["L1"])
    assert cfg.camera.latency == 0.03 and cfg.camera.noise == 0
