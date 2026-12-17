"""A synthetic stereo rig for the tracker's tests: two pinhole cameras with a little lens distortion, in aniposelib's
conventions (the calibration frame is camA's camera frame, in mm; each camera's rvec/tvec map it into that camera),
a desk frame (m, z up) like world_frame.npz's, and a ball bouncing on a paddle seen by both cameras with the real
rig's timing faults: camB stamps its frames later than camA by a fixed delay, stamps jitter, a late read stamps a
stretch of camB's frames one interval late (the tracker's alias case), and some frames miss the ball.

Only numpy and OpenCV, so the tests run without aniposelib."""

import cv2
import numpy as np

SIZE = (800, 600)


class FakeCamera:
    """The parts of an aniposelib Camera that the tracker reads."""

    def __init__(self, K, D, rvec, tvec, size=SIZE):
        self.K, self.D = np.asarray(K, float), np.asarray(D, float)
        self.rvec, self.tvec, self.size = np.asarray(rvec, float), np.asarray(tvec, float), tuple(size)

    def get_camera_matrix(self):
        return self.K

    def get_distortions(self):
        return self.D

    def get_rotation(self):
        return self.rvec

    def get_translation(self):
        return self.tvec

    def get_size(self):
        return self.size


class FakeCameraGroup:
    """The parts of an aniposelib CameraGroup that the tracker and the delay search use, done with OpenCV: linear
    triangulation of undistorted points, and reprojection errors per camera."""

    def __init__(self, cameras):
        self.cameras = list(cameras)

    def project(self, X):
        """(N, 3) mm in the calibration frame -> (C, N, 2) px."""
        X = np.asarray(X, float).reshape(-1, 3)
        return np.stack([cv2.projectPoints(X, c.rvec, c.tvec, c.K, c.D)[0].reshape(-1, 2) for c in self.cameras])

    def triangulate(self, p2d):
        """(C, N, 2) px -> (N, 3) mm."""
        p2d = np.asarray(p2d, float)
        und = [cv2.undistortPoints(p2d[i].reshape(-1, 1, 2), c.K, c.D).reshape(-1, 2)
               for i, c in enumerate(self.cameras)]
        P = [np.hstack([cv2.Rodrigues(c.rvec)[0], c.tvec[:, None]]) for c in self.cameras]
        out = np.empty((p2d.shape[1], 3))
        for n in range(p2d.shape[1]):
            rows = []
            for i in range(len(self.cameras)):
                x, y = und[i][n]
                rows += [x * P[i][2] - P[i][0], y * P[i][2] - P[i][1]]
            X = np.linalg.svd(np.array(rows))[2][-1]
            out[n] = X[:3] / X[3]
        return out

    def reprojection_error(self, p3ds, p2ds, mean=False):
        err = self.project(p3ds) - np.asarray(p2ds, float)
        return np.linalg.norm(err, axis=-1).mean(0) if mean else err


def look_at(c, target, up=(0.0, 0.0, 1.0)):
    """Desk-to-camera rotation for a camera at c looking at target (OpenCV axes: x right, y down, z forward)."""
    z = np.asarray(target, float) - np.asarray(c, float)
    z /= np.linalg.norm(z)
    x = np.cross(-np.asarray(up, float), z)
    x /= np.linalg.norm(x)
    return np.stack([x, np.cross(z, x), z])


def make_rig():
    """-> (cg, R, t): the camera group and the calibration-to-desk transform (p_desk = R @ X_mm / 1000 + t).
    Cameras ~0.7 m apart, 1 m in front of the paddle and toed in, as on the real bar."""
    target = np.array([0.0, 0.0, 0.25])
    centres = [np.array([0.36, -0.95, 0.30]), np.array([-0.34, -0.98, 0.32])]
    Rs = [look_at(c, target) for c in centres]
    ts = [-R @ c for R, c in zip(Rs, centres)]
    K = [np.array([[700.0, 0, 402.0], [0, 699.0, 297.0], [0, 0, 1]]),
         np.array([[705.0, 0, 396.0], [0, 704.0, 304.0], [0, 0, 1]])]
    D = [np.array([-0.06, 0.03, 0.0005, -0.0004, 0.0]), np.array([-0.05, 0.02, -0.0003, 0.0002, 0.0])]
    # calibration frame = camA's frame, in mm
    Ra, ta = Rs[0], ts[0]
    cams = []
    for k in range(2):
        Rk = Rs[k] @ Ra.T                                   # camA frame -> camera k
        tk = (ts[k] - Rk @ ta) * 1000.0
        cams.append(FakeCamera(K[k], D[k], cv2.Rodrigues(Rk)[0].ravel(), tk))
    return FakeCameraGroup(cams), Ra.T, -Ra.T @ ta


def flight(t_end=2.4, z0=0.40, e=0.85, g=9.81, drift=(0.03, -0.02)):
    """The ball's desk position as a function of time: dropped from z0 over the paddle (z = 0 at the face), bouncing
    with restitution e and a slow sideways drift (m/s), at rest on the face once its bounces are under 0.1 mm (with
    e < 1 they would never add up to a long t_end). -> function t -> (3,) m."""
    segments = [(0.0, z0, 0.0)]                             # (start time, start z, start vz) of each arc
    t_imp = np.sqrt(2 * z0 / g)
    v_in = g * t_imp
    while t_imp < t_end:
        v_out = e * v_in
        if v_out < 0.05:
            break
        segments.append((t_imp, 0.0, v_out))
        t_imp += 2 * v_out / g
        v_in = v_out

    def at(t):
        t = max(t, 0.0)                                     # held at z0 until the drop
        s0, z_s, vz = [s for s in segments if s[0] <= t][-1]
        tt = t - s0
        return np.array([drift[0] * t, drift[1] * t, max(0.0, z_s + vz * tt - 0.5 * g * tt * tt)])

    return at


def detections(cg, R, t, at, t_end=2.4, b_delay=0.0021, fps=(121.0, 119.0), jitter_s=0.0004, noise_px=0.15,
               miss=0.03, alias_stretches=((0.9, 1.0),), seed=0):
    """Raw detections as the cameras' reader threads produce them: [(t_stamp, cam, (u, v) or None)], sorted by
    stamp. camB's stamps are late by b_delay; inside each alias stretch (start, end s) camB's stamps are one more
    frame interval late. Exposures start at 0.2 s, the moment the ball is dropped."""
    rng = np.random.default_rng(seed)
    Rinv, out = R.T, []
    for cam, rate in enumerate(fps):
        F = 1.0 / rate
        k = 0
        while True:
            t_exp = 0.2 + k * F + (0.0013 if cam else 0.0)
            if t_exp > t_end:
                break
            k += 1
            stamp = t_exp + rng.normal(0.0, jitter_s)
            if cam == 1:
                stamp += b_delay + sum(F for a, b in alias_stretches if a <= t_exp < b)
            if rng.random() < miss:
                out.append((stamp, cam, None))
                continue
            X = Rinv @ (at(t_exp - 0.2) - t) * 1000.0          # desk m -> calibration mm
            uv = cg.project(X[None])[cam, 0] + rng.normal(0.0, noise_px, 2)
            w, h = cg.cameras[cam].size
            out.append((stamp, cam, (float(uv[0]), float(uv[1])) if 0 <= uv[0] < w and 0 <= uv[1] < h else None))
    out.sort(key=lambda e: e[0])
    return out


def raw_arrays(events):
    """Per camera {t, u, v} arrays (NaN u = no ball), as DelayLock.arrays() and the take files hold them."""
    out = []
    for cam in (0, 1):
        rows = [(te, np.nan, np.nan) if uv is None else (te, uv[0], uv[1]) for te, c, uv in events if c == cam]
        out.append(dict(zip(("t", "u", "v"), np.array(rows, float).T)))
    return out
