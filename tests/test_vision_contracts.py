"""What vision/ promises any task, on the synthetic stereo rig (tests/stereo_rig.py): a detector is anything that
meets Detector, the tracking pipeline finds events only with the finder its caller gives it, and Stereo locates a
still object from unpaired frames."""

import numpy as np
import pytest

from bouncer.vision.detector import BallDetector, Detection, Detector, DetectParams
from bouncer.vision.events import BounceEvents
from bouncer.vision.pipeline import TrackingPipeline
from bouncer.vision.stereo import Stereo, Tracker3D
from tests import stereo_rig as rig

B_DELAY = 0.0021


@pytest.fixture(scope="module")
def scene():
    cg, R, t = rig.make_rig()
    at = rig.flight()
    return cg, R, t, rig.detections(cg, R, t, at, b_delay=B_DELAY)


def det(uv):
    return None if uv is None else Detection(uv[0], uv[1], 10.0, 0.9)


def accepted(cg, R, t, events):
    trk = Tracker3D(cg, R, t, B_DELAY)
    return [q for te, cam, uv in events for q in trk.add(cam, te, uv) if q["ok"]]


def feed(pl, events):
    for te, cam, uv in events:
        pl.submit(cam, te, det(uv))


# -- detectors ---------------------------------------------------------------------------------------------------------
def test_the_ball_detector_is_a_detector():
    assert isinstance(BallDetector(DetectParams()), Detector)

    class StillObject:                                    # a pick-and-place detector would look like this
        def __call__(self, gray):
            return Detection(1.0, 2.0, 3.0, 1.0), None

        def set_background(self, gray):
            pass

    assert isinstance(StillObject(), Detector) and not isinstance(object(), Detector)


# -- events come from the caller ---------------------------------------------------------------------------------------
def test_without_an_event_finder_the_pipeline_finds_no_events(scene):
    cg, R, t, events = scene
    with TrackingPipeline(cg, R, t, b_delay=B_DELAY) as pl:
        pl.start_take()
        feed(pl, events)
        take = pl.stop_take()
    assert take["events"] == [] and pl.snapshot()["last_events"] == {}
    assert len([q for q in take["points"] if q["ok"]]) == len(accepted(cg, R, t, events))


def test_the_callers_event_finder_gets_every_accepted_point_and_its_events_are_kept(scene):
    cg, R, t, events = scene
    made = []

    class EveryTenth:
        def __init__(self):
            self.seen = []
            made.append(self)

        def add(self, t_, p):
            self.seen.append(t_)
            return [{"type": "tenth", "t": t_}] if len(self.seen) % 10 == 0 else []

    with TrackingPipeline(cg, R, t, b_delay=B_DELAY, events=EveryTenth) as pl:
        pl.start_take()
        feed(pl, events)
        take = pl.stop_take()
    want = [q["t"] for q in accepted(cg, R, t, events)]
    assert len(made) == 1 and made[0].seen == want
    assert [e["t"] for e in take["events"]] == want[9::10]
    assert pl.snapshot()["last_events"]["tenth"]["t"] == want[9::10][-1]


def test_bounce_events_passed_in_are_the_ones_found_from_the_points_directly(scene):
    cg, R, t, events = scene
    with TrackingPipeline(cg, R, t, b_delay=B_DELAY, events=BounceEvents) as pl:
        pl.start_take()
        feed(pl, events)
        take = pl.stop_take()
    be = BounceEvents()
    direct = [e for q in accepted(cg, R, t, events) for e in be.add(q["t"], q["p"])]
    assert [(e["type"], e["t"]) for e in take["events"]] == [(e["type"], e["t"]) for e in direct]
    assert {"impact", "apex"} <= set(pl.snapshot()["last_events"])


# -- a still object, no time sync --------------------------------------------------------------------------------------
def views(cg, R, t, p_desk, frames=(90, 70), noise_px=0.2, miss=0.05, outliers=3, seed=1):
    """Each camera's detections of a still object at p_desk over its own number of frames, unpaired: noise, frames
    with nothing found (None), and a few wrong detections far off."""
    rng = np.random.default_rng(seed)
    X = R.T @ (np.asarray(p_desk, float) - t) * 1000.0
    out = []
    for cam, n in enumerate(frames):
        uv = cg.project(X[None])[cam, 0]
        dets = [None if rng.random() < miss else tuple(uv + rng.normal(0.0, noise_px, 2)) for _ in range(n)]
        for k in range(outliers):
            dets[k] = tuple(uv + [60.0, -45.0])
        out.append(dets)
    return out


def test_a_still_object_is_located_from_unpaired_frames():
    cg, R, t = rig.make_rig()
    p = np.array([0.05, -0.02, 0.30])
    a, b = views(cg, R, t, p)
    fix = Stereo(cg).locate_static(a, b)
    assert np.linalg.norm(fix.desk(R, t) - p) < 0.001                 # within 1 mm despite noise and outliers
    assert fix.reproj < 0.3
    assert fix.n == (sum(d is not None for d in a), sum(d is not None for d in b))
    assert max(fix.spread) < 0.6                                      # a still object: about the pixel noise


def test_exact_views_give_the_exact_point():
    cg, R, t = rig.make_rig()
    p = np.array([-0.04, 0.03, 0.18])
    a, b = views(cg, R, t, p, frames=(5, 8), noise_px=0.0, miss=0.0, outliers=0)
    fix = Stereo(cg).locate_static(a, b)
    np.testing.assert_allclose(fix.desk(R, t), p, atol=1e-6)
    assert fix.reproj < 1e-3 and fix.spread == (0.0, 0.0)


def test_an_object_that_moved_shows_in_the_spread():
    cg, R, t = rig.make_rig()
    a1, b1 = views(cg, R, t, [0.0, 0.0, 0.25], frames=(40, 40), outliers=0)
    a2, b2 = views(cg, R, t, [0.03, 0.0, 0.25], frames=(40, 40), outliers=0, seed=2)
    fix = Stereo(cg).locate_static(a1 + a2, b1 + b2)
    assert max(fix.spread) > 5.0


def test_a_camera_with_no_detection_is_an_error():
    cg, _, _ = rig.make_rig()
    with pytest.raises(ValueError, match="no camB detection"):
        Stereo(cg).locate_static([(400.0, 300.0)], [None, None])
