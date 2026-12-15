"""Live 3D ball tracker (plan R7, first minimal version): both cameras -> ball position and velocity in the desk frame.

    .venv-calib/bin/python spike/track3d.py                        # live, both cameras
    .venv-calib/bin/python spike/track3d.py --label toss           # name for saved takes
    .venv-calib/bin/python spike/track3d.py --video                # also save both cameras' frames with each take
    .venv-calib/bin/python spike/track3d.py --replay runs/<take> [--swap]   # offline, a saved ball_bounce take

Keys (live):  b background (ball out of view first)   n forget it   SPACE start/stop a take   q quit
              r re-measure the camB delay (after the lock)

After each launch, toss the ball through both views a few times (calibration tosses): the tracker measures the
timing offset between the cameras from them and locks it (orange line until then, "camB delay" on the status line
after). Takes recorded before the lock use 0 ms and say "not locked" in report.json.

Method, kept minimal on purpose (docs/plans/anipose-setup.md "After this"; add complexity only on a shown failure):
  1. Each camera's reader thread runs the 2D detector (spike/detect.py, settings from detect_params.json).
  2. Pairing by timestamp: every camA detection is paired with camB's 2D track linearly interpolated to camA's
     time, only when camB has detections within MAXGAP on both sides (same as calib/gravity3d.py). This waits
     for camB's frames up to one frame past camA's time (step 6), so it adds ~1-2 frames (8-16 ms) of latency.
  3. Triangulation with the aniposelib calibration (cg.triangulate, which undistorts), then into the desk frame
     from calib/<session>/world_frame.npz (metres, Z up, origin at the board centre).
  4. Velocity: straight-line fit over the last VEL_N points of an unbroken run (gap < RUN_GAP). This is the
     velocity at the middle of the window, ~VEL_N/2 frames old; under gravity alone v_z reads ~g*that lag high
     (~0.2 m/s for 5 points). No Kalman filter, no drag, no prediction yet.
  5. Points with reprojection > REPROJ_MAX are marked bad and kept out of the velocity fit (see REPROJ_MAX).
  6. Frame aliases: camB is tried at the locked delay and +/- one frame, best reprojection wins (see Tracker3D).
  Re-acquisition is per frame (no gating), so a lost ball comes back as soon as both cameras see it.

Per-bounce events (plan R9: impact time, apex height, lateral drift) come from spike/events.py, fed with the accepted
points; the latest bounce is shown on the status line.

A take saves <runs>/<stamp>-track3d-<label>/: track.csv (t, x, y, z, vx, vy, vz, reproj_px, ok, alias), camA.npz and
camB.npz (raw 2D detections with uncorrected timestamps, the same fields as ball_bounce's left/right.npz), events.jsonl
(one bounce event per line, see spike/events.py), and report.json (with an "events" summary).
"""

import argparse
import collections
import json
import os
import queue
import sys
import threading
import time

import cv2
import numpy as np
import aniposelib as al

sys.path.insert(0, os.path.dirname(__file__))
from events import BounceEvents, summarize_events  # noqa: E402  (plan R9)

ROOT = os.path.join(os.path.dirname(__file__), "..")
SESSION = os.path.join(ROOT, "calib", "20261213-161233")
MAXGAP = 0.010   # s; camB must have detections this close on both sides of a camA time
RUN_GAP = 0.030  # s; a longer gap between 3D points starts a new run (velocity resets)
VEL_N = 5        # points in the velocity fit
# camB delay: subtracted from camB's timestamps before pairing; how much later camB stamps a frame than camA does for
# the same moment (negative = camB stamps earlier). It is NOT constant across launches (2026-12-13: -2.0 to -2.5 ms on
# the first track3d launch, +0.5 to +1.0 ms on the ball_bounce gravity launch; stable within a launch), so live runs
# measure it once from calibration tosses and lock it (DelayLock). Reprojection grows with ball speed when it's off.
CAMB_DELAY = 0.0         # used until the lock (and the default for nothing else)
LOCK_MOVING = 150        # moving camA detections needed before locking (~1.3 s of flight at 120 fps)
LOCK_MOVE_PX = 3.0       # camA detection counts as moving if it moved this far since the previous frame
LOCK_MAX_PX = 1.0        # accept the lock only if the best delay's median reprojection is below this...
LOCK_CONTRAST = 1.5      # ...and the delays 2 ms either side are at least this much worse (the minimum is sharp)
# Points whose mean reprojection error is above this are marked ok=False and kept out of the velocity fit and the
# lock rate. Added 2026-12-13 after the first live takes: with the delay corrected, 13-27% of points were still over
# 2 px, in streaks of 5-8 frames at 3-12 px (one camera's frames briefly arriving late) and a few at 100+ px (a
# different blob, hand or sleeve, in one camera). Not stamp jitter: smoothing the stamps didn't help.
REPROJ_MAX = 3.0


def npy(x):
    return x.detach().cpu().numpy() if hasattr(x, "detach") else np.asarray(x)


class Stereo:
    """Two-camera triangulation (linear DLT on undistorted points) and reprojection error, from the aniposelib
    calibration. Same results as cg.triangulate / cg.reprojection_error (within 0.2 mm, checked 2026-12-13 on 800
    live pairs) at ~0.03 ms per point instead of ~0.8 ms, so several candidates per frame are affordable."""

    def __init__(self, cg):
        self.cams = []
        for c in cg.cameras:
            K = npy(c.get_camera_matrix()).astype(float)
            D = npy(c.get_distortions()).astype(float)
            rv = npy(c.get_rotation()).astype(float)
            tv = npy(c.get_translation()).astype(float)
            self.cams.append((K, D, rv, tv, np.hstack([cv2.Rodrigues(rv)[0], tv[:, None]])))

    def __call__(self, uva, uvb):
        """-> (X in mm, calibration frame; mean reprojection error in px)."""
        rows = []
        for uv, (K, D, _, _, P) in zip((uva, uvb), self.cams):
            x, y = cv2.undistortPoints(np.array([[uv]], float), K, D).reshape(2)
            rows += [x * P[2] - P[0], y * P[2] - P[1]]
        X = np.linalg.svd(np.array(rows))[2][-1]
        X = X[:3] / X[3]
        e = np.mean([np.hypot(*(cv2.projectPoints(X[None], rv, tv, K, D)[0].reshape(2) - uv))
                     for uv, (K, D, rv, tv, _) in zip((uva, uvb), self.cams)])
        return X, float(e)


class Tracker3D:
    """Feed 2D detections from both cameras in arrival order; get 3D points out.

    add(cam, t, uv) with cam 0 (camA) or 1 (camB), t in seconds, uv = (u, v) or None (no ball in that frame).
    Returns a list of new points, each a dict: t, p (desk frame, m, shape 3), v (m/s or None), reproj (px), ok
    (reproj <= REPROJ_MAX; rejected points have v None and don't enter the velocity fit), alias (-1, 0, +1: which
    frame shift of camB was used).

    Frame aliases (added 2026-12-13, option (b)): a frame is stamped when cap.read() returns, and a late read stamps
    it up to one frame late, so for stretches of frames the true camB offset is b_delay +/- one frame interval. For
    each camA frame the tracker tries camB at b_delay - F, b_delay and b_delay + F (F = camB's median frame interval)
    and keeps the one with the lowest reprojection. At low speed the candidates look alike, and there it barely
    matters. Costs one more frame (~8 ms) of latency, to have camB's frames for the +F candidate.
    """

    def __init__(self, cg, R, t, b_delay=CAMB_DELAY, aliases=True):
        self.stereo = Stereo(cg)
        self.R, self.t = R, t
        self.b_delay = b_delay
        self.shifts = (-1, 0, 1) if aliases else (0,)
        self.a = collections.deque()               # camA (t, u, v) waiting for camB to catch up
        self.b = collections.deque(maxlen=32)      # recent camB frames (t corrected, u, v); u None = no ball
        self.run = collections.deque(maxlen=VEL_N)  # recent 3D points (t, p) of the current run

    def add(self, cam, t, uv):
        if cam == 0:
            if uv is not None:
                self.a.append((t, uv[0], uv[1]))
        else:
            self.b.append((t - self.b_delay,) + ((None, None) if uv is None else (uv[0], uv[1])))
        return self._drain()

    def _frame(self):
        if len(self.b) < 4:
            return 1 / 120
        tb = [s[0] for s in self.b]
        return float(np.median(np.diff(tb)))

    def _interp(self, tq):
        """camB's (u, v) at corrected time tq, from the two camB frames around it; None if either has no ball or
        is more than MAXGAP away."""
        b = self.b
        for k in range(len(b) - 1, 0, -1):
            if b[k - 1][0] <= tq <= b[k][0]:
                (t0, u0, v0), (t1, u1, v1) = b[k - 1], b[k]
                if u0 is None or u1 is None or tq - t0 >= MAXGAP or t1 - tq >= MAXGAP:
                    return None
                w = (tq - t0) / max(t1 - t0, 1e-9)
                return u0 + w * (u1 - u0), v0 + w * (v1 - v0)
        return None

    def _drain(self):
        out = []
        if not self.b:
            return out
        F = self._frame()
        reach = max(self.shifts) * F
        while self.a and self.b[-1][0] >= self.a[0][0] + reach:
            ta, ua, va = self.a.popleft()
            best = None
            for k in self.shifts:
                uvb = self._interp(ta + k * F)
                if uvb is None:
                    continue
                X, rp = self.stereo((ua, va), uvb)
                if best is None or rp < best[1]:
                    best = (X, rp, k)
            if best is not None:
                out.append(self._point(ta, *best))
        return out

    def _point(self, t, X, rp, alias):
        p = self.R @ (X / 1000.0) + self.t
        if rp > REPROJ_MAX:
            return {"t": t, "p": p, "v": None, "reproj": rp, "ok": False, "alias": alias}
        if self.run and t - self.run[-1][0] > RUN_GAP:
            self.run.clear()
        self.run.append((t, p))
        v = None
        if len(self.run) >= 3:
            tt = np.array([s[0] for s in self.run])
            P = np.array([s[1] for s in self.run])
            v = np.polyfit(tt - tt.mean(), P, 1)[0]                # slope of each axis, m/s
        return {"t": t, "p": p, "v": v, "reproj": rp, "ok": True, "alias": alias}


class VideoRecorder:
    """Saves one camera's frames during a take (--video): <take>/<name>.avi (MJPG, gray, scaled by `scale`) and
    <name>_t.npy (each written frame's capture stamp, same clock as camA/camB.npz). The reader thread only puts
    frames on a queue (on_frame); a writer thread resizes and encodes, so capture isn't held up by the encoder.
    If the queue backs up (encoder too slow), frames are dropped and counted rather than stalling capture."""

    def __init__(self, name, scale=0.5, fps=120, qmax=240):
        self.name, self.scale, self.fps = name, scale, fps
        self.q = queue.Queue(maxsize=qmax)
        self.active = False
        self.thread = None

    def start(self, d):
        self.path, self.t, self.dropped = os.path.join(d, f"{self.name}.avi"), [], 0
        self.writer = None
        self.active = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def on_frame(self, t, gray):
        if not self.active:
            return
        try:
            self.q.put_nowait((t, gray))
        except queue.Full:
            self.dropped += 1

    def _run(self):
        while True:
            item = self.q.get()
            if item is None:
                break
            t, gray = item
            small = cv2.resize(gray, None, fx=self.scale, fy=self.scale, interpolation=cv2.INTER_AREA)
            if self.writer is None:
                h, w = small.shape
                self.writer = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*"MJPG"), self.fps, (w, h), False)
            self.writer.write(small)
            self.t.append(t)

    def stop(self):
        """-> {frames, dropped}. Waits for the queue to drain."""
        if not self.active:
            return None
        self.active = False
        self.q.put(None)
        self.thread.join()
        if self.writer is not None:
            self.writer.release()
        np.save(self.path[:-4] + "_t.npy", np.array(self.t))
        return {"frames": len(self.t), "dropped": self.dropped, "scale": self.scale}


def load_calib(session):
    cg = al.CameraGroup.load(os.path.join(session, "calibration.toml"))
    W = np.load(os.path.join(session, "world_frame.npz"))
    return cg, W["R"], W["t"]


def moving(A):
    """Mask of camA detections that moved more than LOCK_MOVE_PX since the previous frame (static frames carry no
    timing information and only flatten the reprojection-vs-delay curve)."""
    du = np.hypot(np.diff(A["u"]), np.diff(A["v"]))
    dt = np.diff(A["t"])
    return np.concatenate([[False], (du > LOCK_MOVE_PX) & (dt < 0.02)])


def delay_curve(cg, A, B, only_moving=True):
    """[(delay s, median reprojection px)] over -6..+6 ms, delay in CAMB_DELAY's convention, from raw 2D tracks
    A, B (dicts of arrays t, u, v; NaN u = no ball)."""
    ka, kb = ~np.isnan(A["u"]), ~np.isnan(B["u"])
    if only_moving:
        ka &= moving(A)
    ta, ua, va = A["t"][ka], A["u"][ka], A["v"][ka]
    tb, ub, vb = B["t"][kb], B["u"][kb], B["v"][kb]
    curve = []
    if len(ta) < 20 or len(tb) < 20:
        return curve
    for d in np.arange(-6.0, 6.01, 0.25) / 1000:
        tq = ta + d                  # camA time ta matches camB stamp ta + d: camB stamps d later
        j = np.searchsorted(tb, tq)
        ok = (j > 0) & (j < len(tb))
        j = np.clip(j, 1, len(tb) - 1)
        ok &= (tq - tb[j - 1] < MAXGAP) & (tb[j] - tq < MAXGAP)
        if ok.sum() < 20:
            continue
        w = (tq - tb[j - 1]) / np.maximum(tb[j] - tb[j - 1], 1e-9)
        pb = np.stack([ub[j - 1] + w * (ub[j] - ub[j - 1]), vb[j - 1] + w * (vb[j] - vb[j - 1])], 1)
        p2d = np.stack([np.stack([ua, va], 1)[ok], pb[ok]])
        X = npy(cg.triangulate(p2d))
        curve.append((d, float(np.median(np.linalg.norm(npy(cg.reprojection_error(X, p2d, mean=False)),
                                                        axis=-1).mean(0)))))
    return curve


def best_b_delay(cg, A, B):
    """(delay s, median reprojection px, contrast) at the minimum of delay_curve, or (None, None, None).
    contrast = the worse-or-equal of the errors 2 ms either side, divided by the minimum."""
    c = delay_curve(cg, A, B)
    if not c:
        return None, None, None
    d, e = min(c, key=lambda x: x[1])
    side = [e2 for d2, e2 in c if abs(abs(d2 - d) - 0.002) < 1e-6]
    contrast = min(side) / e if side else None
    return d, e, contrast


class DelayLock:
    """Collects raw 2D detections after launch and measures camB's delay once, from calibration tosses.
    add(cam, t, uv); try_lock() -> delay (s) once there is enough motion and the minimum is clear, else None."""

    def __init__(self, cg):
        self.cg = cg
        self.raw = ([], [])          # per camera: (t, u, v), NaN u when no ball
        self.status = "toss the ball through both views to lock the camB delay"
        self.result = None

    def add(self, cam, t, uv):
        self.raw[cam].append((t, np.nan, np.nan) if uv is None else (t, uv[0], uv[1]))
        if len(self.raw[cam]) > 1200:                     # keep ~10 s
            del self.raw[cam][:200]

    def arrays(self):
        return [dict(zip(("t", "u", "v"), np.array(r, dtype=float).T)) for r in self.raw]

    def try_lock(self):
        if len(self.raw[0]) < 50 or len(self.raw[1]) < 50:
            return None
        A, B = self.arrays()
        n = int(moving(A).sum())
        if n < LOCK_MOVING:
            self.status = f"toss the ball through both views to lock the camB delay ({n}/{LOCK_MOVING})"
            return None
        d, e, con = best_b_delay(self.cg, A, B)
        self.result = {"delay_ms": None if d is None else d * 1000, "reproj_px": e, "contrast": con, "n_moving": n}
        if d is None or e > LOCK_MAX_PX or con is None or con < LOCK_CONTRAST:
            self.status = (f"no clear camB delay yet ({'-' if d is None else f'{d*1000:+.2f} ms'}, "
                           f"{'-' if e is None else f'{e:.2f} px'}, contrast {'-' if con is None else f'{con:.1f}'}); "
                           "keep tossing")
            for r in self.raw:                            # start over with fresh tosses
                r.clear()
            return None
        return d


def summarize(points, raw, cg=None, raw_full=None):
    """Numbers for report.json and the console."""
    rep = {"n_points": len(points)}
    if cg is not None and raw_full is not None:
        d, e, con = best_b_delay(cg, *raw_full)
        if d is not None:
            rep["camB_delay_ms_best"] = d * 1000
            rep["reproj_px_median_at_best_delay"] = e
            rep["delay_contrast"] = con
    for name, (t, u) in raw.items():
        rep[f"{name}_frames"] = len(t)
        rep[f"{name}_found"] = float(np.mean(~np.isnan(u))) if len(u) else 0.0
    if points:
        rp_all = np.array([q["reproj"] for q in points])
        rep["reproj_px_median_all"] = float(np.median(rp_all))
        rep["rejected_share"] = float(np.mean(rp_all > REPROJ_MAX))
        al_ = np.array([q.get("alias", 0) for q in points])
        rep["alias_share"] = {"-1": float(np.mean(al_ == -1)), "0": float(np.mean(al_ == 0)), "+1": float(np.mean(al_ == 1))}
    points = [q for q in points if q.get("ok", True)]            # stats below: accepted points only
    if points:
        T = np.array([q["t"] for q in points])
        P = np.array([q["p"] for q in points])
        rp = np.array([q["reproj"] for q in points])
        n_a = len(raw["camA"][0]) or 1
        rep.update({
            "paired_share_of_camA_frames": len(points) / n_a,
            "reproj_px_median": float(np.median(rp)), "reproj_px_p90": float(np.percentile(rp, 90)),
            "z_m_min": float(P[:, 2].min()), "z_m_max": float(P[:, 2].max()),
            "xy_m_median": [float(np.median(P[:, 0])), float(np.median(P[:, 1]))],
            "longest_gap_ms": float(np.diff(T).max() * 1000) if len(T) > 1 else None,
        })
        # Gravity check on the 3D track (same idea as calib/gravity3d.py): quadratic fits over 0.12 s windows
        acc, res = [], []
        for i in range(0, len(T), 5):
            m = (T >= T[i]) & (T < T[i] + 0.12)
            if m.sum() >= 10 and np.all(np.diff(T[m]) < 0.03):
                tt = T[m] - T[m].mean()
                C = np.polyfit(tt, P[m], 2)
                fit = np.stack([np.polyval(C[:, k], tt) for k in range(3)], 1)
                acc.append(2 * C[0]); res.append(np.sqrt(np.mean((fit - P[m]) ** 2)))
        if len(acc) >= 4:
            acc, res = np.array(acc), np.array(res)
            good = res < np.percentile(res, 50)
            rep["accel_z_median"] = float(np.median(acc[good, 2]))     # want about -9.8 (Z is up)
            rep["accel_abs_median"] = float(np.median(np.linalg.norm(acc[good], axis=1)))
    return rep


def replay(run, session, swap, b_delay=None, aliases=True):
    """Run the tracker over a saved take, frames fed in timestamp order as they would arrive.
    Reads ball_bounce's left/right.npz (left = camA) or this script's camA/camB.npz (raw, uncorrected stamps)."""
    cg, R, t = load_calib(session)
    if os.path.exists(f"{run}/camA.npz"):
        A, B = dict(np.load(f"{run}/camA.npz")), dict(np.load(f"{run}/camB.npz"))
    else:
        A, B = dict(np.load(f"{run}/left.npz")), dict(np.load(f"{run}/right.npz"))
    if swap:
        A, B = B, A
    ev = [(ta, 0, u, v) for ta, u, v in zip(A["t"], A["u"], A["v"])]
    ev += [(tb, 1, u, v) for tb, u, v in zip(B["t"], B["u"], B["v"])]
    ev.sort(key=lambda e: e[0])
    if b_delay is None:                                   # default: the take's own best delay (what a lock would find)
        b_delay = best_b_delay(cg, A, B)[0] or 0.0
    trk = Tracker3D(cg, R, t, b_delay, aliases)
    points, t0 = [], time.perf_counter()
    for te, cam, u, v in ev:
        points += trk.add(cam, te, None if np.isnan(u) else (u, v))
    ms = (time.perf_counter() - t0) / max(len(ev), 1) * 1000
    rep = summarize(points, {"camA": (A["t"], A["u"]), "camB": (B["t"], B["u"])}, cg, (A, B))
    be, evs = BounceEvents(), []
    for q in points:
        if q["ok"]:
            evs += be.add(q["t"], q["p"])
    rep["events"] = summarize_events(evs)
    rep["cost_ms_per_frame"] = ms
    rep["camB_delay_ms_used"] = b_delay * 1000
    print(os.path.basename(run.rstrip("/")), json.dumps(rep, indent=1))
    return points, rep


def live(session, label, thresh, b_delay=None, aliases=True, video=None):
    from cams import open_pair, stats_text
    from detect import BallDetector, DetectParams, draw

    cg, R, t = load_calib(session)
    params = DetectParams.load()
    if thresh is not None:
        params.thresh = thresh
    dets = {}

    def factory(i):
        dets[i] = BallDetector(params)
        return dets[i]

    cams = open_pair(process_factory=factory, history_len=256)
    recs = []
    if video:
        recs = [VideoRecorder(c.name, video) for c in cams]
        for c, r in zip(cams, recs):
            c.on_frame = r.on_frame
        print(f"video: on, saved with each take at scale {video}")
    lock_info = None
    lock_d = DelayLock(cg) if b_delay is None else None
    if b_delay is None:
        b_delay = CAMB_DELAY
        print("camB delay: not locked yet; toss the ball through both views a few times")
    else:
        print(f"camB delay fixed at {b_delay*1000:+.2f} ms (--b-delay-ms)")
    trk = Tracker3D(cg, R, t, b_delay, aliases)
    bounce = BounceEvents()
    last_imp, last_apex = None, None
    last_check = 0.0
    last_seq = [0, 0]
    recent = collections.deque(maxlen=240)          # 3D points for the status line and lock rate (~2 s)
    take, take_pts, take_raw, take_dir, take_ev = False, [], None, None, []
    cost = collections.deque(maxlen=240)
    win = "track3d (b bg, n clear, r redo calibration, SPACE take, q quit)"
    cv2.namedWindow(win)
    BTN = (1040, 8, 1272, 44)                     # "redo calibration" button, window pixels (x0, y0, x1, y1)
    ui = {"redo": False}

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and BTN[0] <= x <= BTN[2] and BTN[1] <= y <= BTN[3]:
            ui["redo"] = True

    cv2.setMouseCallback(win, on_mouse)
    try:
        while True:
            # merge both cameras' new frames in timestamp order, then feed the tracker
            ev = []
            for k, c in enumerate(cams):
                for seq, tf, res in c.history_since(last_seq[k]):
                    last_seq[k] = seq
                    det = res[0] if res else None
                    ev.append((tf, k, det))
            ev.sort(key=lambda e: e[0])
            t0 = time.perf_counter()
            for tf, k, det in ev:
                if lock_d is not None:
                    lock_d.add(k, tf, None if det is None else (det.u, det.v))
                new = trk.add(k, tf, None if det is None else (det.u, det.v))
                recent.extend(q for q in new if q["ok"])
                evs = [e for q in new if q["ok"] for e in bounce.add(q["t"], q["p"])]
                for e in evs:
                    if e["type"] == "impact":
                        last_imp = e
                    else:
                        last_apex = e
                if take:
                    take_pts += new
                    take_ev += evs
                    take_raw[k].append((tf, det))
            if ev:
                cost.append((time.perf_counter() - t0) * 1000 / len(ev))

            if lock_d is not None and time.perf_counter() - last_check > 0.5:
                last_check = time.perf_counter()
                d = lock_d.try_lock()
                if d is not None:
                    b_delay = d
                    trk = Tracker3D(cg, R, t, b_delay, aliases)
                    bounce = BounceEvents()
                    recent.clear()
                    print(f"camB delay locked: {d*1000:+.2f} ms ({lock_d.result})")
                    lock_info = lock_d.result
                    lock_d = None
            frames = [c.latest() for c in cams]
            if any(f[2] is None or f[3] is None for f in frames):
                time.sleep(0.01)
                continue
            now = time.perf_counter()
            fresh = [q for q in recent if now - q["t"] < 1.0]
            fps_a = cams[0].stats()["fps"] or 120.0
            lock = len(fresh) / fps_a                  # share of the last second's camA frames with a 3D point
            if recent and now - recent[-1]["t"] < 0.1:
                q = recent[-1]
                p = q["p"] * 1000
                vtxt = "" if q["v"] is None else "   v %5.2f %5.2f %5.2f m/s" % tuple(q["v"])
                text = f"x {p[0]:6.0f} y {p[1]:6.0f} z {p[2]:6.0f} mm{vtxt}   reproj {q['reproj']:.2f}px"
            else:
                text = "no 3D ball"
            text2 = f"lock {lock*100:3.0f}%   tracker {np.median(cost) if cost else 0:.2f} ms/frame" + \
                    (f"   camB delay {b_delay*1000:+.2f} ms" if lock_d is None else "") + \
                    (f"   REC {len(take_pts)}" if take else "")
            text3 = ""
            if last_imp is not None and now - last_imp["t"] < 2.0:
                per = "-" if last_imp["period"] is None else f"{last_imp['period']*1000:.0f} ms"
                dr = "-" if last_imp["dxy"] is None else "%+.0f %+.0f mm" % tuple(1000 * np.array(last_imp["dxy"]))
                text3 = f"bounce: period {per}   drift {dr}"
                if last_apex is not None and last_apex["t"] > last_imp["t"] and last_apex["h"] is not None:
                    text3 += f"   apex {last_apex['h']*1000:.0f} mm above impact"
            views = []
            for c, f in zip(cams, frames):
                vis = cv2.cvtColor(cv2.resize(f[2], None, fx=0.5, fy=0.5), cv2.COLOR_GRAY2BGR)
                draw(vis, f[3][0], 0.5)
                cv2.putText(vis, stats_text(c) + ("  bg" if dets[c.index].background is not None else ""),
                            (10, 390), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
                views.append(vis)
            vis = np.hstack(views)
            cv2.putText(vis, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.putText(vis, text2, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 0, 255) if take else (0, 255, 255), 2)
            if text3:
                cv2.putText(vis, text3, (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
            if lock_d is not None:
                cv2.putText(vis, lock_d.status, (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 128, 255), 2)
            cv2.rectangle(vis, BTN[:2], BTN[2:], (40, 40, 160), -1)
            cv2.rectangle(vis, BTN[:2], BTN[2:], (255, 255, 255), 1)
            cv2.putText(vis, "redo calibration (r)", (BTN[0] + 12, BTN[1] + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (255, 255, 255), 2)
            cv2.imshow(win, vis)
            key = cv2.waitKey(5) & 0xFF
            if key == ord("b"):
                for c in cams:
                    dets[c.index].set_background(c.latest()[2])
            elif key == ord("n"):
                for d in dets.values():
                    d.set_background(None)
            elif key == ord("r") or ui["redo"]:
                # redo the camB delay calibration from scratch, locked or not (button or r)
                ui["redo"] = False
                lock_d, lock_info, b_delay = DelayLock(cg), None, CAMB_DELAY
                trk = Tracker3D(cg, R, t, b_delay, aliases)
                bounce = BounceEvents()
                recent.clear()
                last_imp = last_apex = None
                print("camB delay: calibration restarted; toss the ball through both views a few times")
            elif key == ord(" "):
                if not take:
                    take, take_pts, take_raw, take_ev = True, [], ([], []), []
                    take_dir = os.path.join(ROOT, "runs", time.strftime("%Y%m%d-%H%M%S") + f"-track3d-{label}")
                    if recs:
                        os.makedirs(take_dir, exist_ok=True)
                        for r in recs:
                            r.start(take_dir)
                    print("take started:", take_dir)
                else:
                    take = False
                    vinfo = {r.name: r.stop() for r in recs} or None
                    save_take(take_dir, take_pts, take_raw, params, session, cg, b_delay,
                              lock_info if lock_d is None else "not locked", take_ev, vinfo)
            elif key == ord("q"):
                if take:
                    vinfo = {r.name: r.stop() for r in recs} or None
                    save_take(take_dir, take_pts, take_raw, params, session, cg, b_delay,
                              lock_info if lock_d is None else "not locked", take_ev, vinfo)
                break
    finally:
        for c in cams:
            c.close()
        cv2.destroyAllWindows()


def save_take(d, pts, raw, params, session, cg, b_delay, lock_info=None, evs=(), video=None):
    os.makedirs(d, exist_ok=True)
    rawnp, full = {}, []
    for name, rows in zip(("camA", "camB"), raw):
        arr = {k: np.array([r[0] for r in rows]) if k == "t" else
               np.array([np.nan if r[1] is None else getattr(r[1], k) for r in rows])
               for k in ("t", "u", "v", "r", "circ")}
        np.savez(os.path.join(d, f"{name}.npz"), **arr)
        rawnp[name] = (arr["t"], arr["u"])
        full.append(arr)
    with open(os.path.join(d, "track.csv"), "w") as f:
        f.write("t,x,y,z,vx,vy,vz,reproj_px,ok,alias\n")
        for q in pts:
            v = q["v"] if q["v"] is not None else (np.nan,) * 3
            f.write("%.6f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.3f,%d,%d\n" % (q["t"], *q["p"], *v, q["reproj"], q["ok"],
                                                                     q["alias"]))
    with open(os.path.join(d, "events.jsonl"), "w") as f:
        for e in evs:
            f.write(json.dumps(e) + "\n")
    rep = summarize(pts, rawnp, cg, full)
    rep["events"] = summarize_events(list(evs))
    if video:
        rep["video"] = video
    rep.update({"session": os.path.relpath(session, ROOT), "detect": vars(params), "camB_delay_ms_used": b_delay * 1000, "delay_lock": lock_info, "REPROJ_MAX": REPROJ_MAX,
                "MAXGAP": MAXGAP, "RUN_GAP": RUN_GAP, "VEL_N": VEL_N})
    with open(os.path.join(d, "report.json"), "w") as f:
        json.dump(rep, f, indent=1)
    print("saved", d, json.dumps(rep, indent=1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--session", default=SESSION, help="calib/<session> with calibration.toml and world_frame.npz")
    ap.add_argument("--label", default="take")
    ap.add_argument("--thresh", type=int, help="override the saved brightness cutoff")
    ap.add_argument("--replay", nargs="+", help="saved ball_bounce take folder(s) instead of live cameras")
    ap.add_argument("--swap", action="store_true", help="replay: left/right.npz are camB/camA (pre-fix takes)")
    ap.add_argument("--b-delay-ms", type=float,
                    help="fix camB's timestamp delay relative to camA instead of measuring it (live: from "
                         "calibration tosses, then locked; replay: from the whole take)")
    ap.add_argument("--video", nargs="?", const=0.5, type=float,
                    help="live: save both cameras' frames with each take (<cam>.avi, MJPG gray) at this scale "
                         "(default 0.5, i.e. 640x400)")
    ap.add_argument("--no-alias", action="store_true", help="don't try camB at +/- one frame (for comparison)")
    a = ap.parse_args()
    bd = None if a.b_delay_ms is None else a.b_delay_ms / 1000
    if a.replay:
        for run in a.replay:
            replay(run, a.session, a.swap, bd, not a.no_alias)
    else:
        live(a.session, a.label, a.thresh, bd, not a.no_alias, a.video)


if __name__ == "__main__":
    main()
