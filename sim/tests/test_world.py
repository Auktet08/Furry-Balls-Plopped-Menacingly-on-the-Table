import json
import math
from pathlib import Path

import numpy as np
import pytest

from sim import run as run_mod
from sim.config import CameraConfig, RunConfig
from sim.impact import drag_coeff
from sim.stroke import fall_time
from sim.world import fly, run_episode

PERFECT_CAMERA = dict(jitter=0.0, late_frac=0.0, alias_frac=0.0, noise=0.0, latency=0.0)


def still_drop(cd, height=0.30, duration=1.5):
    c = RunConfig(duration=duration, strategy="rhythm")
    c.stroke.shape = "still"
    c.controller.stages = [1]
    c.physics.e_n, c.physics.cd = 0.85, cd
    c.drop.height = height
    c.drop.phase = 0.0
    return run_episode(c)


def test_still_paddle_rebound_apex_without_drag():
    _, log = still_drop(cd=0.0)
    assert log["apexes"][0]["h"] == pytest.approx(0.85 ** 2 * 0.30, abs=0.001)


def test_drag_lowers_the_rebound_and_flight_timing_matches_a_reference():
    _, log0 = still_drop(cd=0.0)
    _, log1 = still_drop(cd=0.47)
    assert log1["apexes"][0]["h"] < log0["apexes"][0]["h"]
    kd = drag_coeff(0.47, 1.2, 0.02) / 0.0027
    assert log1["bounces"][0]["t"] == pytest.approx(fall_time(0.30, 9.81, kd), abs=0.001)


def test_sim_flight_follows_recorded_arcs():
    """Launch the sim ball at each recorded release of the taped take and compare it with the recorded ball
    100-200 ms later (the bin spike/replay_mujoco.py reports), before the next contact."""
    from sim.camera import TAPED_TAKE
    d = np.genfromtxt(TAPED_TAKE / "track.csv", delimiter=",", names=True)
    d = d[d["ok"] == 1]
    T, P = d["t"], np.stack([d["x"], d["y"], d["z"]], 1)
    evs = [json.loads(line) for line in open(TAPED_TAKE / "events.jsonl")]
    rel = [e["release"] for e in evs if e["type"] == "apex" and "release" in e]
    lows = sorted(e["t_low"] for e in evs if e["type"] == "impact")
    errs = []
    for r in rel:
        tt, pp = fly(RunConfig().physics, r["p"], r["v"], 0.2)
        nxt = [t for t in lows if t > r["t"] + 0.02]
        for dt in (0.100, 0.125, 0.150, 0.175, 0.200):
            tq = r["t"] + dt
            j = int(np.searchsorted(T, tq))
            if j == 0 or j >= len(T) or T[j] - T[j - 1] > 0.02 or (nxt and tq > nxt[0] - 0.02):
                continue
            w = (tq - T[j - 1]) / (T[j] - T[j - 1])
            real = P[j - 1] + w * (P[j] - P[j - 1])
            errs.append(np.linalg.norm(pp[int(round(dt / 0.0005))] - real))
    assert len(errs) > 300
    assert np.median(errs) < 0.005


def test_designed_drop_with_no_lag_bounces_at_the_target_apex():
    c = RunConfig(strategy="rhythm")
    c.command.lag, c.command.jitter = 0.0, 0.0
    c.camera = CameraConfig(**PERFECT_CAMERA)
    s, log = run_episode(c)
    assert s["pass"] and s["survival_s"] == pytest.approx(10.0, abs=0.01)
    assert abs(s["apex_last3s"]["min"] - 0.25) < 0.01 and abs(s["apex_last3s"]["max"] - 0.25) < 0.01
    b = log["bounces"][3]
    assert b["v_in"][2] < -2.0 and b["v_out"][2] > 2.0             # logged incoming velocity is the incoming one


def test_drop_beside_the_paddle_is_a_missed_paddle():
    c = RunConfig(duration=2.0)
    c.drop.dx = 0.075 + 0.10
    s, _ = run_episode(c)
    assert s["failure"] == "missed paddle" and s["bounces"] == 0


def test_result_folders_are_new_and_runs_repeat(tmp_path, monkeypatch):
    monkeypatch.setattr(run_mod, "RESULTS", tmp_path)
    c = RunConfig(duration=2.0, seed=7)
    out1, s1 = run_mod.headless(c.copy(), "t")
    out2, s2 = run_mod.headless(c.copy(), "t")
    assert out1 != out2 and out1.exists() and out2.exists()
    assert json.loads((out1 / "summary.json").read_text()) == json.loads((out2 / "summary.json").read_text())
    assert RunConfig.load(out1 / "config.json") == c


def test_video_has_the_expected_frames(tmp_path, monkeypatch):
    import cv2
    monkeypatch.setattr(run_mod, "RESULTS", tmp_path)
    c = RunConfig(duration=1.0)
    out, s = run_mod.headless(c, "v", video=True)
    f = out / "video.mp4"
    assert f.exists() and f.stat().st_size > 10_000
    cap = cv2.VideoCapture(str(f))
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.release()
    span = s["survival_s"] + s["t_release"]                 # the trace covers the stroke start too
    assert abs(n - span * 30) <= 2


def test_grip_slip_tips_the_face_per_hit_and_is_reported():
    c = RunConfig(duration=3.0, strategy="rhythm")
    c.command.lag, c.command.jitter = 0.0, 0.0
    c.camera = CameraConfig(**PERFECT_CAMERA)
    c.drop.slip_deg_per_hit = 0.1
    s, _ = run_episode(c)
    assert s["grip"]["slip_tilt_end_deg"] == pytest.approx(0.1 * s["bounces"], rel=1e-6)
    assert 0.2 < s["grip"]["peak_moment_Nm"] < 2.0          # paddle weight and stroke on the grip


def test_a_flight_hidden_from_start_to_end_counts_as_uncommitted():
    c = RunConfig(duration=3.0, strategy="rhythm")
    c.command.lag, c.command.jitter = 0.0, 0.0
    c.camera = CameraConfig(**PERFECT_CAMERA)
    seen, _ = run_episode(c)
    c.camera.dropout_window = 2.0          # frames within 1 s of a contact are hidden: no flight is ever seen
    hidden, log = run_episode(c)
    assert seen["bounces"] >= 5 and seen["flights_uncommitted"] == 0
    assert hidden["bounces"] >= 5 and hidden["flights_uncommitted"] == hidden["bounces"]
    assert sum(hidden["commit_skips"].values()) == 0 and log["commits"] == []


def timed_drop(height, release_err, stages, cue_height=None):
    c = RunConfig(duration=1.0, strategy="rhythm")
    c.camera = CameraConfig(**PERFECT_CAMERA)
    c.controller.stages = stages
    c.drop.height, c.drop.release_err, c.drop.cue_height = height, release_err, cue_height
    return run_episode(c)[0]


@pytest.mark.parametrize("height", [0.15, 0.25, 0.40])
def test_an_on_time_release_lands_on_the_designed_phase(height):
    assert abs(timed_drop(height, 0.0, [1, 2, 3, 4, 5])["first_timing_err_ms"]) < 5


def test_a_late_release_lands_late_by_the_same_time():
    assert timed_drop(0.25, 0.050, [1])["first_timing_err_ms"] == pytest.approx(50, abs=5)   # + : ball late


def test_a_cue_timed_for_25_cm_lands_a_lower_drop_early():
    from sim.world import stroke_design
    c = RunConfig()
    des, kd = stroke_design(c), drag_coeff(0.47, 1.2, 0.02) / 0.0027
    early = fall_time(0.22 - des.z_impact, 9.81, kd) - fall_time(0.25 - des.z_impact, 9.81, kd)
    assert timed_drop(0.22, 0.0, [1], cue_height=0.25)["first_timing_err_ms"] == pytest.approx(1000 * early, abs=5)


def test_the_first_commitment_is_level_by_default_on_the_mirror_only_and_old_configs_keep_their_tilt():
    mirror, rhythm = RunConfig(), RunConfig(strategy="rhythm")
    assert mirror.level_first() and not rhythm.level_first()
    old = mirror.to_dict()
    del old["controller"]["level_first"]                       # a config saved before the switch
    assert not RunConfig.from_dict(old).level_first()


def test_mirror_configs_saved_before_the_eased_first_fall_load_without_it():
    old = RunConfig().to_dict()
    del old["mirror"]["ease_first"]
    assert RunConfig.from_dict(old).mirror.ease_first is False
    assert RunConfig.from_dict(RunConfig().to_dict()).mirror.ease_first is True
    stored = Path(__file__).resolve().parents[1] / "results"
    assert not RunConfig.load(stored / "20261214-031929-mirror-dropset-n200-stage1/base_config.json").mirror.ease_first
    assert RunConfig.load(stored / "20261214-032147-mirror-dropset-n200-stage1-ease/base_config.json").mirror.ease_first
