"""The tracker-to-base transform: where spike/track3d.py's points (its "desk" frame, from the calibration board) sit
in the Lite 6 base frame (z up, against gravity). The vision process applies it before it sends a point:

    p_base = R @ p_tracker + t

Stored as JSON: {"R": 3x3, "t": [x, y, z], "source": "...", "rms_m": ...}. Ways to get it:
  - a shift only (R = identity): the tracker point that should land on the nominal face centre (from_shift); the
    home default, as the old --face-desk option
  - a fit from matched points (fit_from_points): the same physical points measured by the tracker and in the base
    frame (for example a ball resting on the paddle at several arm poses, its base-frame centre from the arm's
    forward kinematics plus the ball radius along the face normal). Kabsch least squares, no scale.
"""

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


@dataclass
class RigidTransform:
    R: np.ndarray = field(default_factory=lambda: np.eye(3))
    t: np.ndarray = field(default_factory=lambda: np.zeros(3))
    source: str = ""
    rms_m: float | None = None        # fit residual, when fitted from points

    def apply(self, p):
        return self.R @ np.asarray(p, float) + self.t

    def save(self, path):
        raise NotImplementedError

    @classmethod
    def load(cls, path):
        raise NotImplementedError

    @classmethod
    def from_shift(cls, tracker_point, base_point):
        """Axes kept, tracker_point moved onto base_point."""
        raise NotImplementedError


def fit_from_points(p_tracker, p_base):
    """Kabsch: the rotation and translation that best map p_tracker (N x 3) onto p_base (N x 3), N >= 3 points not on
    one line. -> RigidTransform with rms_m set."""
    raise NotImplementedError
