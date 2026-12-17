"""The live 3D ball tracker: both cameras -> ball position and velocity in the desk frame, with its window or headless.

    python -m bouncer track                          # live, both cameras, with the window
    python -m bouncer track --label toss             # name for saved takes
    python -m bouncer track --video                  # also save both cameras' frames with each take
    python -m bouncer track --headless --background [--record] [--seconds 60]    # no window
    python -m bouncer track --replay runs/<take> [--swap]    # offline, a saved take

Runs in the camera venv (.venv-calib: OpenCV 4 and aniposelib). `bouncer send live` runs the same tracker and sends
its points to the control process.

Keys (window):  b background (ball out of view first)   n forget it   SPACE start/stop a take   q quit
                r re-measure the camB delay (after the lock)

After each launch, toss the ball through both views a few times (calibration tosses): the tracker measures the
timing offset between the cameras from them and locks it (orange line until then, "camB delay" on the status line
after). Takes recorded before the lock use 0 ms and say "not locked" in report.json.

Headless: no window and no keys; a status line every 2 s, Ctrl-C (or --seconds) ends it. --background takes the
detectors' background from the frames 1 s after start (keep the ball out of view until then), --record saves the
whole run as one take.

Threads: each camera's reader thread detects the ball; the tracking thread (bouncer/vision/pipeline.py) pairs,
triangulates and hands every accepted point to its listeners at once; the window only reads snapshots. The method
is in bouncer/vision/stereo.py, per-bounce events (plan R9) in bouncer/vision/events.py, what a take saves in
bouncer/vision/takes.py.

LiveTracker takes its detector and its event finder from the caller. This command (and `bouncer send live`, which
runs it) passes the ball detector and the bounce events; both are the bounce task's and move there with the rest
of the ball code.
"""

import argparse
import json
import logging
import os
import time

from bouncer import paths
from bouncer.vision.camera import open_pair
from bouncer.vision.detector import BallDetector, DetectParams
from bouncer.vision.events import BounceEvents
from bouncer.vision.pipeline import TrackingPipeline
from bouncer.vision.stereo import calibration_size_mismatch, latest_session, load_calib
from bouncer.vision.takes import VideoRecorder, replay, save_take

log = logging.getLogger(__name__)


class LiveTracker:
    """One live session: calibration, both cameras with their detectors, the tracking pipeline, and takes.
    listeners: on_point(t, p) functions, called on the tracking thread with every accepted point. detector_factory:
    callable(camera index) -> a Detector (bouncer/vision/detector.py) for that camera; None: the ball detector with
    the saved settings (and thresh). events: the event finder factory TrackingPipeline takes (None: no events)."""

    def __init__(self, session, label="take", thresh=None, b_delay=None, aliases=True, video=None, listeners=(),
                 detector_factory=None, events=None):
        self.session, self.label = session, label
        self.cg, R, t = load_calib(session)
        self.params = DetectParams.load()
        if thresh is not None:
            self.params.thresh = thresh
        self.dets = {}
        make = detector_factory if detector_factory is not None else (lambda i: BallDetector(self.params))

        def factory(i):
            self.dets[i] = make(i)
            return self.dets[i]

        self.cams = open_pair(process_factory=factory, history_len=256)
        try:
            mismatch = calibration_size_mismatch(self.cg, [c.mode for c in self.cams])
            if mismatch:
                raise SystemExit(f"calibration {session} is for another capture mode: {mismatch}. Calibrate this "
                                 "mode (docs/plans/anipose-setup.md) or choose another session with --session.")
            self.recs = []
            if video:
                self.recs = [VideoRecorder(c.name, video) for c in self.cams]
                for c, r in zip(self.cams, self.recs):
                    c.on_frame = r.on_frame
                log.info("video: on, saved with each take at scale %s", video)
            self.pipeline = TrackingPipeline(self.cg, R, t, b_delay, aliases, listeners, events=events)
            if b_delay is None:
                log.info("camB delay: not locked yet; toss the ball through both views a few times")
            else:
                log.info("camB delay fixed at %+.2f ms (--b-delay-ms)", b_delay * 1000)
            self.take_dir = None
            self.pipeline.attach(self.cams)
            self.pipeline.start()
        except BaseException:
            self._close_cameras()
            raise

    def check(self):
        """Raise if the tracking thread has failed (the main loop calls this, so a dead tracker ends the run)."""
        if self.pipeline.failed is not None:
            raise RuntimeError("the tracking thread failed") from self.pipeline.failed

    def set_background(self):
        for c in self.cams:
            self.dets[c.index].set_background(c.latest()[2])

    def clear_background(self):
        for d in self.dets.values():
            d.set_background(None)

    def toggle_take(self):
        if self.take_dir is None:
            self.take_dir = os.path.join(paths.RUNS, time.strftime("%Y%m%d-%H%M%S") + f"-track3d-{self.label}")
            if self.recs:
                os.makedirs(self.take_dir, exist_ok=True)
                for r in self.recs:
                    r.start(self.take_dir)
            self.pipeline.start_take()
            log.info("take started: %s", self.take_dir)
        else:
            self._save_take()

    def _save_take(self):
        take_dir, self.take_dir = self.take_dir, None
        data = self.pipeline.stop_take()
        vinfo = {r.name: r.stop() for r in self.recs} or None
        if data is not None:
            save_take(take_dir, data["points"], data["raw"], self.params, self.session, self.cg, data["b_delay"],
                      data["lock"], data["events"], vinfo)

    def close(self):
        """Save a take still recording, stop the pipeline, close the cameras."""
        try:
            if self.take_dir is not None:
                if self.pipeline.failed is None:
                    self._save_take()
                else:                                          # nothing to save from a failed tracker
                    for r in self.recs:
                        r.stop()
        finally:
            for c in self.cams:
                c.on_result = None
            self.pipeline.stop()
            self._close_cameras()

    def _close_cameras(self):
        for c in self.cams:
            c.close()


def run_headless(live, seconds=None, background=False, record=False):
    if background:
        time.sleep(1.0)
        live.set_background()
        log.info("background taken")
    if record:
        live.toggle_take()
    t_end = None if seconds is None else time.perf_counter() + seconds
    last, last_points = time.perf_counter(), 0
    try:
        while t_end is None or time.perf_counter() < t_end:
            time.sleep(0.25)
            live.check()
            now = time.perf_counter()
            if now - last >= 2.0:
                s = live.pipeline.snapshot()
                rate = (s["points"] - last_points) / (now - last)
                lock = f"camB delay {s['b_delay'] * 1000:+.2f} ms" if s["locked"] else s["lock_status"]
                age = "-" if s["age_ms_p50"] is None else f"{s['age_ms_p50']:.1f} ms"
                print(f"{rate:5.1f} points/s   age p50 {age}   tracker {s['cost_ms']:.2f} ms/frame   {lock}",
                      flush=True)
                last, last_points = now, s["points"]
    except KeyboardInterrupt:
        pass


def live(session, label="take", thresh=None, b_delay=None, aliases=True, video=None, on_point=None, headless=False,
         seconds=None, background=False, record=False):
    """The live tracker. on_point(t, p): called with every accepted point (desk frame, m) as soon as the tracker makes
    it, on the tracking thread (the vision sender sends it from there)."""
    tracker = LiveTracker(session, label, thresh, b_delay, aliases, video, [] if on_point is None else [on_point],
                          events=BounceEvents)
    try:
        if headless:
            run_headless(tracker, seconds, background, record)
        else:
            from bouncer.vision.preview import run_window  # the GUI, only with a window
            run_window(tracker, seconds)
    finally:
        tracker.close()


def main(argv=None, on_point=None):
    ap = argparse.ArgumentParser(prog="bouncer track", description=__doc__.split("\n\n")[0])
    ap.add_argument("--session", help="calib/<session> with calibration.toml and world_frame.npz (default: the "
                                      "newest one; it must have been calibrated at the capture mode)")
    ap.add_argument("--label", default="take")
    ap.add_argument("--thresh", type=int, help="override the saved brightness cutoff")
    ap.add_argument("--replay", nargs="+", help="saved ball_bounce take folder(s) instead of live cameras")
    ap.add_argument("--swap", action="store_true", help="replay: left/right.npz are camB/camA (pre-fix takes)")
    ap.add_argument("--b-delay-ms", type=float,
                    help="fix camB's timestamp delay relative to camA instead of measuring it (live: from "
                         "calibration tosses, then locked; replay: from the whole take)")
    ap.add_argument("--video", nargs="?", const=0.5, type=float,
                    help="live: save both cameras' frames with each take (<cam>.avi, MJPG gray) at this scale "
                         "(default 0.5)")
    ap.add_argument("--no-alias", action="store_true", help="don't try camB at +/- one frame (for comparison)")
    ap.add_argument("--headless", action="store_true", help="live: no window; a status line every 2 s")
    ap.add_argument("--background", action="store_true",
                    help="headless: take the detectors' background 1 s after start (ball out of view)")
    ap.add_argument("--record", action="store_true", help="headless: save the whole run as one take")
    ap.add_argument("--seconds", type=float, help="live: stop after this long")
    a = ap.parse_args(argv)
    if (a.background or a.record) and not a.headless:
        ap.error("--background and --record are for --headless (with the window: keys b and SPACE)")
    session = a.session or latest_session()
    if session is None:
        ap.error(f"no calibration session in {paths.CALIB} (calibration.toml and world_frame.npz); pass --session")
    print(f"calibration: {session}")
    bd = None if a.b_delay_ms is None else a.b_delay_ms / 1000
    if a.replay:
        for run in a.replay:
            _, rep = replay(run, session, a.swap, bd, not a.no_alias)
            print(os.path.basename(run.rstrip("/")), json.dumps(rep, indent=1))
    else:
        live(session, a.label, a.thresh, bd, not a.no_alias, a.video, on_point, a.headless, a.seconds, a.background,
             a.record)


if __name__ == "__main__":
    main()
