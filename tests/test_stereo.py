"""The stereo tracker (bouncer/vision/stereo.py) on a synthetic two-camera stream (tests/stereo_rig.py).

The golden data, tests/data/tracker_golden.npz, is the original spike/track3d.py (commit f13af77, before the move
into the package) run on the same detections: with camB's delay locked, unlocked (0) and without aliases, plus its
delay search. The moved tracker must give the same points; the other tests check the tracker against the truth."""

from pathlib import Path

import numpy as np
import pytest

from bouncer.vision.stereo import (DelayLock, Tracker3D, best_b_delay, calibration_size_mismatch, delay_curve,
                                   latest_session)
from tests import stereo_rig as rig

G = np.load(Path(__file__).parent / "data" / "tracker_golden.npz")


def golden_rig():
    cams = [rig.FakeCamera(K, D, r, t) for K, D, r, t in zip(G["K"], G["D"], G["rvec"], G["tvec"])]
    return rig.FakeCameraGroup(cams), G["R"], G["t"]


def golden_events():
    return [(float(t), int(c), None if np.isnan(uv[0]) else (float(uv[0]), float(uv[1])))
            for t, c, uv in zip(G["ev_t"], G["ev_cam"], G["ev_uv"])]


def track(cg, R, t, events, b_delay, aliases=True):
    trk = Tracker3D(cg, R, t, b_delay, aliases)
    return [q for te, cam, uv in events for q in trk.add(cam, te, uv)]


@pytest.mark.parametrize("name, b_delay, aliases", [("locked", float(G["b_delay"]), True), ("unlocked", 0.0, True),
                                                    ("noalias", float(G["b_delay"]), False)])
def test_the_moved_tracker_gives_the_original_points(name, b_delay, aliases):
    pts = track(*golden_rig(), golden_events(), b_delay, aliases)
    assert len(pts) == len(G[f"{name}_t"])
    np.testing.assert_array_equal([q["t"] for q in pts], G[f"{name}_t"])
    np.testing.assert_array_equal([q["ok"] for q in pts], G[f"{name}_ok"])
    np.testing.assert_array_equal([q["alias"] for q in pts], G[f"{name}_alias"])
    np.testing.assert_allclose([q["p"] for q in pts], G[f"{name}_p"], rtol=0, atol=1e-9)
    np.testing.assert_allclose([q["reproj"] for q in pts], G[f"{name}_reproj"], rtol=0, atol=1e-6)
    v = np.array([np.full(3, np.nan) if q["v"] is None else q["v"] for q in pts])
    np.testing.assert_allclose(v, G[f"{name}_v"], rtol=0, atol=1e-6)


def test_the_moved_delay_search_gives_the_original_result():
    cg, _, _ = golden_rig()
    events = golden_events()
    A, B = rig.raw_arrays(events)
    np.testing.assert_allclose(delay_curve(cg, A, B), G["curve"], rtol=0, atol=1e-9)
    np.testing.assert_allclose(best_b_delay(cg, A, B), G["best"], rtol=0, atol=1e-9)
    lock = DelayLock(cg)
    for te, cam, uv in events:
        lock.add(cam, te, uv)
    assert lock.try_lock() == pytest.approx(float(G["lock"]), abs=1e-12)


# ---- against the truth ----------------------------------------------------------------------------------------------

@pytest.fixture(scope="module")
def scene():
    cg, R, t = rig.make_rig()
    at = rig.flight()
    return cg, R, t, at, rig.detections(cg, R, t, at, b_delay=0.0021)


def test_locked_points_land_on_the_ball(scene):
    cg, R, t, at, events = scene
    pts = [q for q in track(cg, R, t, events, 0.0021) if q["ok"]]
    err = np.array([np.linalg.norm(q["p"] - at(q["t"] - 0.2)) for q in pts])
    assert len(pts) > 200
    assert np.median(err) < 0.002 and np.percentile(err, 95) < 0.005      # stamp jitter at 2-3 m/s is ~1 mm


def test_aliases_recover_the_stretch_where_camB_stamps_a_frame_late(scene):
    cg, R, t, _, events = scene
    stretch = lambda q: 0.91 <= q["t"] < 0.99                     # noqa: E731  (inside the 0.9-1.0 s stretch)
    with_alias = [q for q in track(cg, R, t, events, 0.0021) if stretch(q)]
    without = [q for q in track(cg, R, t, events, 0.0021, aliases=False) if stretch(q)]
    assert sum(q["ok"] and q["alias"] == 1 for q in with_alias) >= 0.8 * len(with_alias) > 5
    assert sum(q["ok"] for q in without) < sum(q["ok"] for q in with_alias)


def test_delay_lock_finds_camBs_delay_from_tosses(scene):
    cg, _, _, _, events = scene
    lock = DelayLock(cg)
    for te, cam, uv in events:
        lock.add(cam, te, uv)
    assert lock.try_lock() == pytest.approx(0.0021, abs=0.00025)   # the search's grid is 0.25 ms


# ---- calibration sessions -------------------------------------------------------------------------------------------

def test_a_calibration_for_another_capture_mode_is_reported():
    cg, _, _ = rig.make_rig()                                      # calibrated at 800x600
    assert calibration_size_mismatch(cg, [(800, 600), (800, 600)]) is None
    msg = calibration_size_mismatch(cg, [(1280, 800), (800, 600)])
    assert "camA calibrated at 800x600, capturing 1280x800" in msg and "camB" not in msg


def test_latest_session_is_the_newest_complete_one(tmp_path):
    for name, files in [("20261213-161233", ("calibration.toml", "world_frame.npz")),
                        ("20261214-041644", ("calibration.toml", "world_frame.npz")),
                        ("20261215-090000", ("calibration.toml",))]:                     # unfinished: no desk frame
        (tmp_path / name).mkdir()
        for f in files:
            (tmp_path / name / f).write_text("")
    assert latest_session(tmp_path) == tmp_path / "20261214-041644"
    assert latest_session(tmp_path / "nothing-here") is None
