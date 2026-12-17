"""The tracking pipeline (bouncer/vision/pipeline.py) on the synthetic stereo rig: its thread gives the tracker's
points to the listeners, locks camB's delay without holding points up, records takes, and reports a failure."""

import logging
import threading
import time

import numpy as np
import pytest

from bouncer.vision.detector import Detection
from bouncer.vision.events import BounceEvents
from bouncer.vision.pipeline import TrackingPipeline
from bouncer.vision.stereo import DelayLock, Tracker3D
from tests import stereo_rig as rig

B_DELAY = 0.0021


@pytest.fixture(scope="module")
def scene():
    cg, R, t = rig.make_rig()
    at = rig.flight()
    return cg, R, t, at, rig.detections(cg, R, t, at, b_delay=B_DELAY)


def det(uv):
    return None if uv is None else Detection(uv[0], uv[1], 10.0, 0.9)


def direct(cg, R, t, events, b_delay):
    trk = Tracker3D(cg, R, t, b_delay)
    return [q for te, cam, uv in events for q in trk.add(cam, te, uv)]


def wait_for(cond, timeout=5.0):
    t_end = time.perf_counter() + timeout
    while not cond():
        assert time.perf_counter() < t_end, "timed out"
        time.sleep(0.005)


def test_listeners_get_every_accepted_point_in_capture_order(scene):
    cg, R, t, _, events = scene
    got = []
    with TrackingPipeline(cg, R, t, b_delay=B_DELAY, listeners=[lambda tt, p: got.append((tt, p))]) as pl:
        for te, cam, uv in events:
            pl.submit(cam, te, det(uv))
    want = [q for q in direct(cg, R, t, events, B_DELAY) if q["ok"]]
    assert [g[0] for g in got] == [q["t"] for q in want]
    assert np.allclose([g[1] for g in got], [q["p"] for q in want], atol=1e-12)
    snap = pl.snapshot()
    assert snap["detections"] == len(events) and snap["points"] == len(want) and snap["locked"]


def test_two_reader_threads_feeding_at_once(scene):
    """Each camera's reader thread submits its own frames in real time; the points still land on the ball."""
    cg, R, t, at, events = scene
    got, t0 = [], time.perf_counter() + 0.05
    clock_events = [(t0 + te - events[0][0], cam, uv) for te, cam, uv in events]

    def reader(cam, pl):
        for te, c, uv in clock_events:
            if c == cam:
                while time.perf_counter() < te:
                    time.sleep(0.0005)
                pl.submit(cam, te, det(uv))

    with TrackingPipeline(cg, R, t, b_delay=B_DELAY, listeners=[lambda tt, p: got.append((tt, p))]) as pl:
        readers = [threading.Thread(target=reader, args=(k, pl)) for k in (0, 1)]
        for r in readers:
            r.start()
        for r in readers:
            r.join()
    assert len(got) > 200
    err = [np.linalg.norm(p - at(tt - t0 + events[0][0] - 0.2)) for tt, p in got]
    assert np.median(err) < 0.002
    assert all(b[0] > a[0] for a, b in zip(got, got[1:]))            # capture order


def test_a_slow_delay_search_does_not_hold_up_points(scene, monkeypatch):
    cg, R, t, _, events = scene
    judge = DelayLock.judge
    timing = {}

    def slow_judge(self, A, B):
        timing.setdefault("search_start", time.perf_counter())       # the first search
        time.sleep(0.5)
        return judge(self, A, B)

    monkeypatch.setattr(DelayLock, "judge", slow_judge)
    got = []
    pl = TrackingPipeline(cg, R, t, b_delay=None, listeners=[lambda tt, p: got.append(time.perf_counter())]).start()
    try:
        half = len(events) // 2
        for te, cam, uv in events[:half]:
            pl.submit(cam, te, det(uv))
        wait_for(lambda: "search_start" in timing)
        for te, cam, uv in events[half:]:
            pl.submit(cam, te, det(uv))
        wait_for(lambda: pl.snapshot()["locked"])
        t_locked = time.perf_counter()
    finally:
        pl.stop()
    assert pl.b_delay == pytest.approx(B_DELAY, abs=0.00025)
    assert pl.lock_info["contrast"] > 1.5
    late = [g for g in got if g > timing["search_start"]]
    assert late and max(late) < timing["search_start"] + 0.4 < t_locked     # delivered while the search slept


def test_redo_starts_the_delay_measurement_over(scene):
    cg, R, t, _, events = scene
    with TrackingPipeline(cg, R, t, b_delay=None) as pl:
        for te, cam, uv in events:
            pl.submit(cam, te, det(uv))
        wait_for(lambda: pl.snapshot()["locked"])
        pl.redo_delay()
        wait_for(lambda: not pl.snapshot()["locked"])
        snap = pl.snapshot()
    assert snap["b_delay"] == 0.0 and snap["recent"] == () and "toss the ball" in snap["lock_status"]


def test_a_take_gets_every_point_and_detection_in_between(scene):
    cg, R, t, _, events = scene
    with TrackingPipeline(cg, R, t, b_delay=B_DELAY, events=BounceEvents) as pl:
        assert pl.stop_take() is None
        pl.start_take()
        for te, cam, uv in events:
            pl.submit(cam, te, det(uv))
        take = pl.stop_take()
    want = direct(cg, R, t, events, B_DELAY)
    assert [q["t"] for q in take["points"]] == [q["t"] for q in want]            # rejected points too
    assert [len(r) for r in take["raw"]] == [sum(c == k for _, c, _ in events) for k in (0, 1)]
    assert take["b_delay"] == B_DELAY and take["lock"] is None and take["events"]


def test_a_failing_listener_stops_the_thread_and_is_reported(scene, caplog):
    cg, R, t, _, events = scene

    def broken(tt, p):
        raise ValueError("listener bug")

    with caplog.at_level(logging.ERROR, logger="bouncer.vision.pipeline"):
        with TrackingPipeline(cg, R, t, b_delay=B_DELAY, listeners=[broken]) as pl:
            for te, cam, uv in events:
                pl.submit(cam, te, det(uv))
            wait_for(lambda: pl.failed is not None)
    assert isinstance(pl.failed, ValueError)
    assert "tracking thread failed" in caplog.text and "listener bug" in caplog.text     # with the traceback
