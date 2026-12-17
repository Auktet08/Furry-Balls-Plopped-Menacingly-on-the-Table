"""spike/latency_check.py's analysis on a synthetic take: a global-shutter camera with known latency watching a
screen that flips with a known display delay."""

import csv
import importlib.util
from pathlib import Path

import numpy as np
import pytest

SPEC = importlib.util.spec_from_file_location(
    "latency_check", Path(__file__).resolve().parents[2] / "spike" / "latency_check.py")
lc = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(lc)


def synthetic_take(latency, display, interval=0.0095, exposure=0.002, seconds=20.0, seed=1):
    rng = np.random.default_rng(seed)
    flip_t, flip_level, t, lvl = [0.5], [0], 0.5, 0
    while t < seconds:
        t += rng.uniform(0.25, 0.45)
        lvl ^= 1
        flip_t.append(t)
        flip_level.append(lvl)
    flip_t, flip_level = np.array(flip_t), np.array(flip_level)
    lit = flip_t + display                                     # when the panel actually changes
    mids = np.arange(0.0, seconds + 1.0, interval) + rng.uniform(0, interval)
    frac = []
    for m in mids:                                             # share of the exposure the panel was white
        a, b = m - exposure / 2, m + exposure / 2
        grid = np.linspace(a, b, 21)
        idx = np.searchsorted(lit, grid, side="right") - 1
        frac.append(np.mean(np.where(idx >= 0, flip_level[np.maximum(idx, 0)], 0)))
    frac = np.array(frac)
    stamps = mids + latency + rng.uniform(0, 0.001, len(mids))  # decode jitter
    thumbs = rng.normal(60, 2, (len(mids), 40, 64))
    thumbs[:, 10:30, 20:44] += 150 * frac[:, None, None]      # the screen covers part of the image
    return flip_t, flip_level, stamps, np.clip(thumbs, 0, 255).astype(np.uint8)


def test_recovers_latency_from_median_and_best_case():
    latency, display, interval = 0.030, 0.012, 0.0095
    flip_t, flip_level, t, thumbs = synthetic_take(latency, display, interval)
    signal, n_px = lc.signal_from_thumbs(thumbs)
    rep = lc.summarize(lc.edge_delays(flip_t, flip_level, t, signal), float(np.median(np.diff(t))), display)
    assert rep["n_edges"] >= 50
    assert rep["latency_est_ms"] == pytest.approx(1000 * latency + 0.5, abs=2.0)   # +0.5: mean decode jitter
    assert rep["latency_best_case_ms"] == pytest.approx(1000 * latency, abs=2.0)
    assert rep["spread_p90_p10_ms"] < 1000 * interval * 1.2


def test_small_screen_in_the_image_still_found():
    flip_t, flip_level, t, thumbs = synthetic_take(0.030, 0.0)
    small = np.random.default_rng(2).normal(60, 2, thumbs.shape)
    small[:, 5:9, 5:11] = thumbs[:, 15:19, 25:31]             # 24 of 2560 px (~1%) see the screen
    signal, n_px = lc.signal_from_thumbs(np.clip(small, 0, 255).astype(np.uint8))
    assert 20 <= n_px <= 30
    rep = lc.summarize(lc.edge_delays(flip_t, flip_level, t, signal), float(np.median(np.diff(t))), 0.0)
    assert rep["latency_est_ms"] == pytest.approx(30.5, abs=2.0)


def test_no_screen_in_view_is_an_error():
    flip_t, flip_level, t, thumbs = synthetic_take(0.03, 0.0)
    flat = np.full_like(thumbs, 80)
    signal, _ = lc.signal_from_thumbs(flat)
    with pytest.raises(ValueError, match="see the screen"):
        lc.edge_delays(flip_t, flip_level, t, signal)


def test_analyze_reads_a_saved_run(tmp_path):
    flip_t, flip_level, t, thumbs = synthetic_take(0.040, 0.0)
    with open(tmp_path / "flips.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_before", "t_after", "level"])
        w.writerows((tf - 0.001, tf, lv) for tf, lv in zip(flip_t, flip_level))
    np.save(tmp_path / "camA_t.npy", t)
    np.save(tmp_path / "camA_thumbs.npy", thumbs)
    np.save(tmp_path / "camB_t.npy", t)
    np.save(tmp_path / "camB_thumbs.npy", np.full_like(thumbs, 80))   # camB faces away
    rep = lc.analyze(tmp_path, display=0.0)
    assert rep["cameras"]["camA"]["latency_est_ms"] == pytest.approx(40.5, abs=2.0)
    assert "error" in rep["cameras"]["camB"]
    assert rep["flip_call_median_ms"] == pytest.approx(1.0, abs=0.01)


def test_flips_the_screen_did_not_show_are_skipped():
    """The window appears only after the first 8 s: flips before then must not match frames (they used to, 1-8 ms
    after the flip, whenever the screen already showed the new level)."""
    latency = 0.030
    flip_t, flip_level, t, thumbs = synthetic_take(latency, 0.0)
    hidden = t < 8.0
    thumbs = thumbs.copy()
    thumbs[hidden, 10:30, 20:44] = thumbs[hidden, 0:20, 0:24]     # screen region shows background only
    signal, _ = lc.signal_from_thumbs(thumbs)
    edges = lc.edge_delays(flip_t, flip_level, t, signal)
    assert edges["unseen"] >= 15
    d = np.concatenate([edges["rising"], edges["falling"]])
    assert d.min() > latency - 0.002


def test_auto_exposure_drift_does_not_move_the_threshold():
    """Both levels creep up by 60% of the contrast over the take (auto exposure): each flip still measures right."""
    latency = 0.030
    flip_t, flip_level, t, thumbs = synthetic_take(latency, 0.0)
    drift = (90 * (t - t[0]) / (t[-1] - t[0]))[:, None, None]
    thumbs = np.clip(thumbs.astype(float) + drift, 0, 255).astype(np.uint8)
    signal, _ = lc.signal_from_thumbs(thumbs)
    rep = lc.summarize(lc.edge_delays(flip_t, flip_level, t, signal), float(np.median(np.diff(t))), 0.0)
    assert rep["latency_est_ms"] == pytest.approx(30.5, abs=2.0)
    assert rep["delay_min_ms"] > 28


def test_a_camera_with_no_frames_is_reported_not_a_crash(tmp_path):
    flip_t, flip_level, t, thumbs = synthetic_take(0.040, 0.0)
    with open(tmp_path / "flips.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_before", "t_after", "level"])
        w.writerows((tf, tf, lv) for tf, lv in zip(flip_t, flip_level))
    np.save(tmp_path / "camA_t.npy", np.array([]))
    np.save(tmp_path / "camA_thumbs.npy", np.zeros((0, 40, 64), np.uint8))
    np.save(tmp_path / "camB_t.npy", t)
    np.save(tmp_path / "camB_thumbs.npy", thumbs)
    rep = lc.analyze(tmp_path, display=0.0)
    assert "stalled" in rep["cameras"]["camA"]["error"]
    assert "latency_est_ms" in rep["cameras"]["camB"]
