"""The live tracker end to end, without cameras: fake cameras render the synthetic rig's ball into 800x600 frames in
real time and run the real detector in their own threads, and bouncer/vision/live.py runs headless on them (the
pipeline, the listeners, the status line, start-up and shut-down)."""

import collections
import threading
import time

import cv2
import numpy as np
import pytest

from bouncer.vision import live as live_mod
from tests import stereo_rig as rig

BALL_R_MM = 20.0


class FakeCamera:
    """The parts of bouncer.vision.camera.Camera the live tracker uses, fed by a render thread."""

    def __init__(self, index, name, process, cg, R, t, at, t0, delay=0.0, fps=120.0, mode=rig.SIZE):
        self.index, self.name, self.mode, self.process = index, name, mode, process
        self.on_result = self.on_frame = None
        self.closed = False
        self._cam, self._cg, self._R, self._t, self._at, self._t0 = index, cg, R, t, at, t0
        self._delay, self._dt = delay, 1.0 / fps
        self._latest = (0, 0.0, None, None)
        self._stamps = collections.deque(maxlen=240)
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _frame(self, t_exp):
        X = self._R.T @ (self._at(t_exp - self._t0) - self._t) * 1000.0
        c = self._cg.cameras[self._cam]
        depth = (cv2.Rodrigues(c.rvec)[0] @ X + c.tvec)[2]
        u, v = self._cg.project(X[None])[self._cam, 0]
        gray = np.zeros(self.mode[::-1], np.uint8)
        cv2.circle(gray, (round(u * 16), round(v * 16)), round(c.K[0, 0] * BALL_R_MM / depth * 16), 255, -1,
                   cv2.LINE_AA, 4)
        return gray

    def _loop(self):
        seq, t_next = 0, time.perf_counter()
        while self._running:
            t_exp = time.perf_counter()
            gray = self._frame(t_exp)
            result = self.process(gray)
            seq += 1
            stamp = t_exp + self._delay
            self._latest = (seq, stamp, gray, result)
            self._stamps.append(stamp)
            if self.on_result is not None:
                self.on_result(seq, stamp, result)
            t_next += self._dt
            time.sleep(max(0.0, t_next - time.perf_counter()))

    def latest(self):
        return self._latest

    def stats(self):
        s = np.array(self._stamps)
        return {"fps": (len(s) - 1) / (s[-1] - s[0]) if len(s) > 2 else 0.0}

    def close(self):
        self._running = False
        self._thread.join(1.0)
        self.closed = True


@pytest.fixture
def fake_rig(monkeypatch):
    cg, R, t = rig.make_rig()
    at = rig.flight(t_end=10.0, e=1.0)                  # keeps bouncing for the whole run
    state = {"cams": [], "t0": None, "mode": rig.SIZE}

    def open_pair(process_factory=None, **kw):
        state["t0"] = time.perf_counter() + 0.1
        state["cams"] = [FakeCamera(i, n, process_factory(i), cg, R, t, at, state["t0"], mode=state["mode"])
                         for i, n in enumerate(("camA", "camB"))]
        return state["cams"]

    monkeypatch.setattr(live_mod, "load_calib", lambda session: (cg, R, t))
    monkeypatch.setattr(live_mod, "open_pair", open_pair)
    return state, at


def test_headless_tracker_sends_points_on_the_ball(fake_rig, capsys):
    state, at = fake_rig
    got = []
    live_mod.live("fake-session", b_delay=0.0, on_point=lambda tt, p: got.append((tt, p)), headless=True,
                  seconds=2.3)
    err = np.array([np.linalg.norm(p - at(tt - state["t0"])) for tt, p in got if tt > state["t0"]])
    assert len(err) > 150                                  # ~120 fps for 2.2 s, minus frames out of view
    assert np.median(err) < 0.003
    assert all(c.closed and c.on_result is None for c in state["cams"])
    assert "points/s" in capsys.readouterr().out


def test_the_live_tracker_runs_the_callers_detector_and_event_finder(fake_rig):
    """LiveTracker takes its detector and event finder from the caller (any task's), one detector per camera."""
    calls = collections.Counter()

    class CountingDetector:
        def __init__(self, i):
            self.i, self.inner = i, live_mod.BallDetector(live_mod.DetectParams())

        def __call__(self, gray):
            calls[self.i] += 1
            return self.inner(gray)

        def set_background(self, gray):
            self.inner.set_background(gray)

    class EveryPoint:
        def add(self, t, p):
            return [{"type": "point", "t": t}]

    tracker = live_mod.LiveTracker("fake-session", b_delay=0.0, detector_factory=CountingDetector,
                                   events=EveryPoint)
    try:
        time.sleep(0.8)
        tracker.check()
        snap = tracker.pipeline.snapshot()
    finally:
        tracker.close()
    assert sorted(tracker.dets) == [0, 1] and all(isinstance(d, CountingDetector) for d in tracker.dets.values())
    assert calls[0] > 30 and calls[1] > 30
    assert snap["points"] > 0 and snap["last_events"]["point"]["t"] > 0


def test_a_calibration_for_another_mode_is_refused_and_the_cameras_closed(fake_rig):
    state, _ = fake_rig
    state["mode"] = (1280, 800)
    with pytest.raises(SystemExit, match="another capture mode"):
        live_mod.live("fake-session", b_delay=0.0, headless=True, seconds=0.1)
    assert all(c.closed for c in state["cams"])


def test_send_live_headless_end_to_end_over_localhost(fake_rig):
    """`bouncer send live --headless`: fake cameras -> detector -> tracking thread -> transform -> UDP -> the control
    process's receiver, stamped on its clock and in the base frame."""
    import bouncer.bounce.sender as sender_cli
    from bouncer.bounce.ball_link import UdpBallSource

    state, at = fake_rig
    src = UdpBallSource(port=0)
    argv = ["live", "--port", str(src.sock.getsockname()[1]), "--shift", "0", "0", "0", "--volume-below", "1.0",
            "--session", "fake-session", "--b-delay-ms", "0", "--headless", "--seconds", "1.5"]
    result, points = {}, []
    sender = threading.Thread(target=lambda: result.update(vs=sender_cli.main(argv)))
    try:
        sender.start()
        while sender.is_alive():                           # drained as it runs, as the control loop does
            points += src.drain()
            time.sleep(0.002)
        time.sleep(0.05)
        points += src.drain()
    finally:
        sender.join()
        src.close()
    vs = result["vs"]
    assert vs.sent > 100 and len(points) == vs.sent and src.lost == 0
    err = [np.linalg.norm(vs.transform.apply(at(p.t_cap - state["t0"])) - p.p) for p in points
           if p.t_cap > state["t0"]]
    assert np.median(err) < 0.003                          # the same clock here, so stamps map 1:1 (+ transit)
    age = vs.age_ms()
    assert 0 < age["p50"] < 50


def test_a_recorded_take_reads_back_through_every_reader(fake_rig, tmp_path, monkeypatch):
    """The take folder is a contract (docs/architecture.md, section 5): what `track --headless --record` writes,
    `send replay`, `events` and `track --replay` read."""
    from bouncer import paths
    from bouncer.vision import events, takes, track_file

    state, at = fake_rig
    monkeypatch.setattr(paths, "RUNS", str(tmp_path))
    monkeypatch.setattr(takes, "load_calib", lambda session: rig.make_rig())
    live_mod.live("fake-session", label="rt", b_delay=0.0, headless=True, seconds=2.3, record=True)
    (take,) = tmp_path.glob("*-track3d-rt")
    for name in ("track.csv", "camA.npz", "camB.npz", "events.jsonl", "report.json"):
        assert (take / name).exists(), name

    T, P = track_file.take_points(take)                    # send replay
    err = [np.linalg.norm(p - at(tt - state["t0"])) for tt, p in zip(T, P) if tt > state["t0"]]
    assert len(err) > 150 and np.median(err) < 0.003
    T2, P2 = events.read_track(str(take))                  # bouncer events
    assert np.array_equal(T, T2) and np.allclose(P, P2)
    points, rep = takes.replay(str(take), "fake-session", swap=False, b_delay=0.0)   # track --replay
    ok = [q for q in points if q["ok"]]
    assert abs(len(ok) - len(T)) <= 0.05 * len(T)          # the raw detections give the live points again
    assert rep["camB_delay_ms_used"] == 0.0
