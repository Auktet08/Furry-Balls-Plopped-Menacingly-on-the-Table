"""The stereo tracker: 2D detections from both cameras -> 3D ball points in the desk frame, and the search for
camB's stamp delay. Also, for any task, a still object's position from many frames (Stereo.locate_static).

Method, kept minimal on purpose (docs/plans/anipose-setup.md "After this"; add complexity only on a shown failure):
  1. Each camera's reader thread runs the 2D detector (bouncer/vision/detector.py, settings from
     config/detect_params.json).
  2. Pairing by timestamp: every camA detection is paired with camB's 2D track linearly interpolated to camA's
     time, only when camB has detections within MAXGAP on both sides (same as calib/gravity3d.py). This waits
     for camB's frames up to one frame past camA's time (step 6), so it adds ~1-2 frames (8-16 ms) of latency.
  3. Triangulation with the aniposelib calibration (linear DLT on undistorted points, see Stereo), then into the
     desk frame from calib/<session>/world_frame.npz (metres, Z up, origin at the board centre).
  4. Velocity: straight-line fit over the last VEL_N points of an unbroken run (gap < RUN_GAP). This is the
     velocity at the middle of the window, ~VEL_N/2 frames old; under gravity alone v_z reads ~g*that lag high
     (~0.2 m/s for 5 points). No Kalman filter, no drag, no prediction yet.
  5. Points with reprojection > REPROJ_MAX are marked bad and kept out of the velocity fit (see REPROJ_MAX).
  6. Frame aliases: camB is tried at the locked delay and +/- one frame, best reprojection wins (see Tracker3D).
  Re-acquisition is per frame (no gating), so a lost ball comes back as soon as both cameras see it.

camB's delay is measured after each launch from calibration tosses (DelayLock): see the constants below.

Moved here from spike/track3d.py (2026-12-17) without changing the method; tests/test_stereo.py checks the moved
code against the original's output on a synthetic stream (tests/data/tracker_golden.npz).
"""

import collections
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from bouncer import paths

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


@dataclass(frozen=True)
class StaticFix:
    """Stereo.locate_static's answer."""
    X: np.ndarray                 # the object's point, mm, calibration frame (as Stereo's)
    reproj: float                 # mean reprojection error of the two cameras' median points, px
    n: tuple                      # detections used, (camA, camB)
    spread: tuple                 # per camera, the distance from its median point within which 90% of its
                                  # detections lie, px: about the pixel noise for a still object and a steady
                                  # detector (a few wrong detections don't count); more means the object moved or
                                  # the detector often found something else

    def desk(self, R, t):
        """The point in the desk frame, m (world_frame.npz's R, t; as Tracker3D maps its points)."""
        return R @ (self.X / 1000.0) + t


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

    def locate_static(self, uvs_a, uvs_b):
        """A still object's point from many frames of each camera's detections, with no time sync: the object doesn't
        move, so the frames need not be paired. Each camera's detections are reduced to their median point (a few
        wrong detections don't move it), and the two medians are triangulated. uvs_a, uvs_b: camA's and camB's
        detections, each (u, v) px or None (nothing found in that frame), any number each. -> StaticFix. Raises
        ValueError if a camera has no detection."""
        medians, spreads, counts = [], [], []
        for name, uvs in (("camA", uvs_a), ("camB", uvs_b)):
            pts = np.array([uv for uv in uvs if uv is not None], float).reshape(-1, 2)
            if len(pts) == 0:
                raise ValueError(f"Stereo.locate_static: no {name} detection")
            m = np.median(pts, axis=0)
            medians.append(m)
            spreads.append(float(np.percentile(np.linalg.norm(pts - m, axis=1), 90)))
            counts.append(len(pts))
        X, e = self(*medians)
        return StaticFix(X, e, tuple(counts), tuple(spreads))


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


def load_calib(session):
    """(CameraGroup, R, t) of calib/<session>: calibration.toml (aniposelib) and world_frame.npz (the desk frame:
    p_desk = R @ X_mm / 1000 + t)."""
    import aniposelib as al  # only here, so the tracker itself runs without it (tests, replays)
    session = Path(session)
    cg = al.CameraGroup.load(str(session / "calibration.toml"))
    W = np.load(session / "world_frame.npz")
    return cg, W["R"], W["t"]


def latest_session(root=None):
    """The newest calib/<session> folder that has both calibration.toml and world_frame.npz, or None. Session
    folders are named by their start time (YYYYMMDD-HHMMSS), so the newest sorts last."""
    root = Path(root) if root is not None else paths.CALIB
    found = sorted(p for p in root.glob("*") if (p / "calibration.toml").exists() and (p / "world_frame.npz").exists())
    return found[-1] if found else None


def calibration_size_mismatch(cg, modes):
    """A message if the calibration was made at another image size than the cameras deliver, else None. A
    calibration holds for one capture mode only (bouncer/vision/camera.py); with another mode's intrinsics every
    point would be triangulated wrong without any error. modes: [(width, height)] per camera, camA first."""
    bad = []
    for name, cam, mode in zip(("camA", "camB"), cg.cameras, modes):
        size = cam.get_size() if hasattr(cam, "get_size") else None
        if size is not None and tuple(int(x) for x in size) != tuple(mode):
            bad.append(f"{name} calibrated at {size[0]}x{size[1]}, capturing {mode[0]}x{mode[1]}")
    return "; ".join(bad) or None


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
    add(cam, t, uv); try_lock() -> delay (s) once there is enough motion and the minimum is clear, else None.

    try_lock() is ready() + judge(*arrays()) + apply(verdict). judge() is the slow part (the delay search) and
    touches none of the lock's state, so the tracking pipeline runs it on copies in another thread and applies
    the verdict on the tracking thread."""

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

    def ready(self):
        """Enough detections from both cameras to search."""
        return len(self.raw[0]) >= 50 and len(self.raw[1]) >= 50

    def judge(self, A, B):
        """The search on raw tracks A, B (arrays()) -> verdict (delay s or None, new status or None, result or None,
        start over: drop the detections so far)."""
        n = int(moving(A).sum())
        if n < LOCK_MOVING:
            return None, f"toss the ball through both views to lock the camB delay ({n}/{LOCK_MOVING})", None, False
        d, e, con = best_b_delay(self.cg, A, B)
        result = {"delay_ms": None if d is None else d * 1000, "reproj_px": e, "contrast": con, "n_moving": n}
        if d is None or e > LOCK_MAX_PX or con is None or con < LOCK_CONTRAST:
            status = (f"no clear camB delay yet ({'-' if d is None else f'{d*1000:+.2f} ms'}, "
                      f"{'-' if e is None else f'{e:.2f} px'}, contrast {'-' if con is None else f'{con:.1f}'}); "
                      "keep tossing")
            return None, status, result, True             # start over with fresh tosses
        return d, None, result, False

    def apply(self, verdict):
        """Take a verdict from judge() -> the delay (s) if it locked, else None."""
        d, status, result, start_over = verdict
        if status is not None:
            self.status = status
        if result is not None:
            self.result = result
        if start_over:
            for r in self.raw:
                r.clear()
        return d

    def try_lock(self):
        if not self.ready():
            return None
        return self.apply(self.judge(*self.arrays()))
