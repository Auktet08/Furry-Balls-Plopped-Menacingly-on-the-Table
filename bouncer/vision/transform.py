"""The tracker-to-base transform: where the stereo tracker's points (its "desk" frame, from the calibration board) sit
in the Lite 6 base frame (z up, against gravity). The vision process applies it before it sends a point:

    p_base = R @ p_tracker + t

Stored as JSON: {"R": 3x3, "t": [x, y, z], "source": "...", "rms_m": ...} (metres). load() checks that R is a proper
rotation (orthonormal, determinant +1), so a hand-edited or mirrored file fails at start-up, not as a paddle in the
wrong place. Ways to get it:
  - a shift only (R = identity): the tracker point that should land on the nominal face centre (from_shift); the
    home default, as the old --face-desk option. It assumes the board's axes are the base's, which they only are
    by luck, so it is for the ghost runs at home, not for the arm.
  - a fit from matched points (fit_from_points, or the CLI bouncer/tools/fit_transform.py with the lab procedure): the same
    physical points measured by the tracker and in the base frame (for example a ball resting on the paddle at
    several arm poses, its base-frame centre from the arm's forward kinematics plus the ball radius along the face
    normal). Kabsch least squares, no scale (both sides are in metres; a scale error would be the stereo
    calibration's, and is better seen in the residuals than absorbed).
"""

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

ROTATION_TOL = 1e-4                   # max |R^T R - I| entry load() accepts: round-off, not a typed-in approximation
MIN_SPREAD = 0.01                     # m: points must spread at least this far off their best-fit line (rms)


@dataclass
class RigidTransform:
    R: np.ndarray = field(default_factory=lambda: np.eye(3))
    t: np.ndarray = field(default_factory=lambda: np.zeros(3))
    source: str = ""
    rms_m: float | None = None        # fit residual, when fitted from points

    def apply(self, p):
        """p: one point (3,) or N points (N, 3), tracker frame, m -> the same shape in the base frame."""
        return np.asarray(p, float) @ self.R.T + self.t

    def save(self, path):
        """Write the JSON file (parent folders are created: calib/ is not in git)."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        rows = ",\n  ".join(json.dumps(r) for r in np.asarray(self.R, float).tolist())   # one row per line
        rms = None if self.rms_m is None else float(self.rms_m)
        path.write_text(f'{{\n "R": [\n  {rows}\n ],\n "t": {json.dumps(np.asarray(self.t, float).tolist())},\n'
                        f' "source": {json.dumps(self.source)},\n "rms_m": {json.dumps(rms)}\n}}\n')

    @classmethod
    def load(cls, path):
        """Read a file written by save(). Raises ValueError on a malformed file or an R that is not a proper rotation
        (a reflection would mirror the ball's motion, and the controller would chase it the wrong way)."""
        d = json.loads(Path(path).read_text())
        if not isinstance(d, dict) or "R" not in d or "t" not in d:
            raise ValueError(f"{path}: a transform needs 'R' (3x3) and 't' (3)")
        unknown = set(d) - {"R", "t", "source", "rms_m"}
        if unknown:
            raise ValueError(f"{path}: unknown fields {sorted(unknown)}")
        R, t = np.asarray(d["R"], float), np.asarray(d["t"], float)
        if R.shape != (3, 3) or t.shape != (3,) or not (np.all(np.isfinite(R)) and np.all(np.isfinite(t))):
            raise ValueError(f"{path}: R must be 3x3 and t 3 finite numbers (got shapes {R.shape}, {t.shape})")
        err = float(np.max(np.abs(R.T @ R - np.eye(3))))
        if err > ROTATION_TOL:
            raise ValueError(f"{path}: R is not orthonormal (|R^T R - I| up to {err:.2g})")
        if np.linalg.det(R) < 0:
            raise ValueError(f"{path}: R is a reflection (determinant -1), not a rotation; one axis is flipped")
        rms = d.get("rms_m")
        return cls(R, t, str(d.get("source", "")), None if rms is None else float(rms))

    @classmethod
    def from_shift(cls, tracker_point, base_point):
        """Axes kept, tracker_point moved onto base_point (both m)."""
        tp, bp = np.asarray(tracker_point, float), np.asarray(base_point, float)
        if tp.shape != (3,) or bp.shape != (3,):
            raise ValueError("from_shift takes two 3-vectors")
        return cls(np.eye(3), bp - tp, f"shift: tracker {np.round(tp, 4).tolist()} -> base {np.round(bp, 4).tolist()}")


def fit_from_points(p_tracker, p_base, min_spread=MIN_SPREAD):
    """Kabsch: the rotation and translation that best map p_tracker (N x 3) onto p_base (N x 3), N >= 3 points not on
    one line. -> RigidTransform with rms_m set (the rms distance between the mapped tracker points and the base
    points, m).

    Raises ValueError for fewer than 3 pairs, non-finite values, or points on (or within min_spread of) one line on
    either side: then the rotation about that line is not determined, and the fit would return an arbitrary one."""
    A, B = np.asarray(p_tracker, float), np.asarray(p_base, float)
    if A.ndim != 2 or A.shape[1] != 3 or A.shape != B.shape:
        raise ValueError(f"need two N x 3 arrays of the same shape (got {A.shape} and {B.shape})")
    if len(A) < 3:
        raise ValueError(f"need at least 3 point pairs, got {len(A)}")
    if not (np.all(np.isfinite(A)) and np.all(np.isfinite(B))):
        raise ValueError("point pairs contain NaN or inf")
    ca, cb = A.mean(0), B.mean(0)
    A0, B0 = A - ca, B - cb
    for name, X in (("tracker", A0), ("base", B0)):
        # rms distance of the points from their best-fit line = the second singular value's share
        spread = np.linalg.svd(X, compute_uv=False)[1] / np.sqrt(len(X))
        if spread < min_spread:
            raise ValueError(f"the {name} points are (nearly) on one line: they spread only {spread*1000:.1f} mm off "
                             f"it (need {min_spread*1000:.0f} mm); spread the poses sideways as well as along")
    U, _, Vt = np.linalg.svd(A0.T @ B0)
    # Reflection fix: the best orthogonal map can be a mirror (always possible for coplanar points, and for noisy or
    # mismatched ones); flipping the least-determined axis gives the best proper rotation instead.
    d = np.sign(np.linalg.det(Vt.T @ U.T)) or 1.0
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    t = cb - R @ ca
    rms = float(np.sqrt(np.mean(np.sum((A @ R.T + t - B) ** 2, axis=1))))
    return RigidTransform(R, t, f"fit_from_points: {len(A)} pairs", rms)
