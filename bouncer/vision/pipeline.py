"""The tracking thread: detections in from the cameras' reader threads, 3D points out to the listeners as soon as the
tracker makes them.

    camA, camB reader threads ── submit(cam, t, det) ──> queue ──> tracking thread
        the delay lock's detections (until it locks), Tracker3D, then for every accepted point the listeners in
        order (the UDP sender first), then the caller's event finder (the bounce task's BounceEvents), the take being
        recorded and the preview's state
    delay-search thread: camB's delay from copies of the raw detections, every 0.5 s until it locks; the tracking
        thread installs the verdict, so the search never holds up a point
    main thread: the window (snapshot()) or the headless loop; keys -> redo_delay(), start_take(), stop_take()

Before this, the tracker ran inside the window loop: every point waited for the drawing and cv2.waitKey(5), and for
the delay search (a fraction of a second, every 0.5 s until the lock) when it ran.

Only the tracking thread touches the tracker, the delay lock, the event finder and the take. Other threads send it
commands (functions it runs) through the same queue as the detections, so a command takes effect exactly between the
detections submitted before it and those after (a take holds what came between its start and stop), and they read
snapshot(). If the tracking thread fails, `failed` holds the exception and the thread stops; the main loop checks it
and exits, so a broken tracker never looks alive.
"""

import collections
import logging
import math
import queue
import threading
import time
from concurrent.futures import Future

import numpy as np

from bouncer.vision.stereo import CAMB_DELAY, DelayLock, Tracker3D

log = logging.getLogger(__name__)

SEARCH_EVERY_S = 0.5      # delay search period until the lock (the old window loop's)
RECENT = 240              # accepted points kept for the preview (~2 s)

_STOP = object()


class TrackingPipeline:
    """Owns the tracker and its thread. b_delay None: measure camB's delay from calibration tosses and lock it;
    a number (s): use it. listeners: functions on_point(t, p) called on the tracking thread with every accepted point
    (desk frame, m), in capture order. events: the task's event finder, as a factory: events() -> an object whose
    add(t, p) takes every accepted point and returns the events it completes, as dicts with at least "type" and "t"
    (bouncer/vision/events.py BounceEvents is the bounce task's). A fresh one is made whenever tracking restarts.
    None: no events."""

    def __init__(self, cg, R, t, b_delay=None, aliases=True, listeners=(), clock=time.perf_counter, events=None):
        self.cg, self.R, self.t, self.aliases = cg, R, t, aliases
        self.listeners = list(listeners)
        self.make_events = events
        self.clock = clock
        self.failed = None
        self._in = queue.SimpleQueue()         # (t, cam, det) from the reader threads, and commands (functions)
        self._jobs = queue.SimpleQueue()       # delay searches for the search thread
        self._state = threading.Lock()         # guards the preview state below
        self._thread = self._search_thread = None
        # tracking-thread state
        self.b_delay = CAMB_DELAY if b_delay is None else float(b_delay)
        self.delay_lock = DelayLock(cg) if b_delay is None else None
        self.lock_info = None
        self.tracker = Tracker3D(cg, R, t, self.b_delay, aliases)
        self.events = None if events is None else events()
        self.take = None                       # (points, (camA rows, camB rows), events) while a take records
        self._searching, self._last_search, self._gen = False, -math.inf, 0
        # preview state, written by the tracking thread under _state
        self._recent = collections.deque(maxlen=RECENT)
        self._cost = collections.deque(maxlen=RECENT)        # tracker ms per detection, per batch
        self._age = collections.deque(maxlen=1000)           # point stamp to listeners done, s
        self._last_events = {}                               # the latest event of each type
        self.detections = self.points = 0

    # ---- lifecycle --------------------------------------------------------------------------------------------------

    def start(self):
        self._thread = threading.Thread(target=self._run, name="tracking", daemon=True)
        self._search_thread = threading.Thread(target=self._search_run, name="delay-search", daemon=True)
        self._thread.start()
        self._search_thread.start()
        return self

    def stop(self, timeout=5.0):
        """Process what is queued, then stop both threads."""
        self._in.put(_STOP)
        self._jobs.put(None)
        for th in (self._thread, self._search_thread):
            if th is not None:
                th.join(timeout)

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()

    def attach(self, cams):
        """Feed the pipeline from cameras whose `process` returns (detection or None, mask): camA first."""
        for k, cam in enumerate(cams):
            cam.on_result = self._receiver(k)

    def _receiver(self, k):
        def on_result(seq, t, result):
            self.submit(k, t, result[0] if result else None)
        return on_result

    def submit(self, cam, t, det):
        """One frame's detection (anything with .u, .v, or None for no ball); safe from any thread."""
        self._in.put((t, cam, det))

    # ---- commands from other threads --------------------------------------------------------------------------------

    def _call(self, fn):
        self._in.put(fn)

    def _call_wait(self, fn, timeout=5.0):
        fut = Future()

        def run():
            try:
                fut.set_result(fn())
            except Exception as e:                       # handed to the caller
                fut.set_exception(e)
        self._call(run)
        return fut.result(timeout)

    def redo_delay(self):
        """Measure camB's delay again from fresh tosses, locked or not (key r)."""
        self._call(self._redo)

    def start_take(self):
        self._call(self._start_take)

    def stop_take(self):
        """-> {points, raw, events, b_delay, lock} recorded since start_take, or None if none was recording."""
        return self._call_wait(self._stop_take)

    def snapshot(self):
        """What the window shows, copied under the lock."""
        lock, take = self.delay_lock, self.take
        with self._state:
            return {"recent": tuple(self._recent), "cost_ms": float(np.median(self._cost)) if self._cost else 0.0,
                    "age_ms_p50": 1000 * float(np.median(self._age)) if self._age else None,
                    "last_events": dict(self._last_events),
                    "b_delay": self.b_delay, "locked": lock is None,
                    "lock_status": None if lock is None else lock.status,
                    "take_points": None if take is None else len(take[0]),
                    "detections": self.detections, "points": self.points}

    # ---- the tracking thread ----------------------------------------------------------------------------------------

    def _run(self):
        try:
            stopping = False
            while not stopping:
                items = [self._in.get()]                     # wait for something, then take all that is queued
                while True:
                    try:
                        items.append(self._in.get_nowait())
                    except queue.Empty:
                        break
                batch = []
                for item in items:
                    if isinstance(item, tuple):
                        batch.append(item)
                        continue
                    self._feed(batch)                        # what came before a command goes first
                    batch = []
                    if item is _STOP:
                        stopping = True
                    else:
                        item()
                self._feed(batch)
                self._maybe_search()
        except Exception as e:                               # reported through `failed`
            self.failed = e
            log.exception("tracking thread failed")

    def _feed(self, batch):
        """Detections (t, cam, det), both cameras' frames in stamp order, through the delay lock and the tracker."""
        if not batch:
            return
        batch.sort(key=lambda e: e[0])
        t0 = self.clock()
        accepted, events = [], []
        for tf, k, det in batch:
            uv = None if det is None else (det.u, det.v)
            if self.delay_lock is not None:
                self.delay_lock.add(k, tf, uv)
            new = self.tracker.add(k, tf, uv)
            for q in new:
                if q["ok"]:
                    for on_point in self.listeners:
                        on_point(q["t"], q["p"])
            ok = [q for q in new if q["ok"]]
            evs = [] if self.events is None else [e for q in ok for e in self.events.add(q["t"], q["p"])]
            accepted += ok
            events += evs
            if self.take is not None:
                points, raw, take_events = self.take
                points += new
                take_events += evs
                raw[k].append((tf, det))
        now = self.clock()
        with self._state:
            self.detections += len(batch)
            self.points += len(accepted)
            self._recent.extend(accepted)
            self._age.extend(now - q["t"] for q in accepted)
            self._cost.append((now - t0) * 1000 / len(batch))
            for e in events:
                self._last_events[e["type"]] = e

    def _reset_tracking(self):
        self.tracker = Tracker3D(self.cg, self.R, self.t, self.b_delay, self.aliases)
        self.events = None if self.make_events is None else self.make_events()
        with self._state:
            self._recent.clear()
            self._last_events.clear()

    def _redo(self):
        self.delay_lock, self.lock_info, self.b_delay = DelayLock(self.cg), None, CAMB_DELAY
        self._gen += 1                                       # a search still running reports to the old lock
        self._reset_tracking()
        log.info("camB delay: calibration restarted; toss the ball through both views a few times")

    def _start_take(self):
        self.take = ([], ([], []), [])

    def _stop_take(self):
        if self.take is None:
            return None
        points, raw, events = self.take
        self.take = None
        return {"points": points, "raw": raw, "events": events, "b_delay": self.b_delay,
                "lock": self.lock_info if self.delay_lock is None else "not locked"}

    # ---- the delay search -------------------------------------------------------------------------------------------

    def _maybe_search(self):
        lock = self.delay_lock
        if lock is None or self._searching or not lock.ready() or self.clock() - self._last_search < SEARCH_EVERY_S:
            return
        self._searching, self._last_search = True, self.clock()
        self._jobs.put((self._gen, lock, lock.arrays()))

    def _search_run(self):
        while True:
            job = self._jobs.get()
            if job is None:
                return
            gen, lock, (A, B) = job
            try:
                verdict = lock.judge(A, B)
            except Exception:                                # logged; the next search tries again
                log.exception("camB delay search failed")
                verdict = None
            self._call(lambda gen=gen, lock=lock, verdict=verdict: self._install(gen, lock, verdict))

    def _install(self, gen, lock, verdict):
        self._searching = False
        if verdict is None or gen != self._gen or lock is not self.delay_lock:
            return
        d = lock.apply(verdict)
        if d is None:
            return
        self.b_delay, self.lock_info, self.delay_lock = d, lock.result, None
        self._reset_tracking()
        log.info("camB delay locked: %+.2f ms (%s)", d * 1000, lock.result)
