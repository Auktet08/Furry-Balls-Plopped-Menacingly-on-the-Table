"""A take's track.csv, read without OpenCV, so the replay sender and the transform fit run in a venv that has no
OpenCV. (The rest of a take's files are in bouncer/vision/takes.py.)"""

from pathlib import Path

import numpy as np


def take_points(take):
    """A take's accepted points (track.csv rows with ok = 1; older takes have no ok column, all their rows count):
    T (s, the take's own clock), P (N x 3, tracker frame, m)."""
    path = Path(take) / "track.csv"
    d = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
    if "ok" in d.dtype.names:
        d = d[d["ok"] == 1]
    if len(d) == 0:
        raise ValueError(f"{path}: no accepted points")
    return d["t"], np.stack([d["x"], d["y"], d["z"]], 1)
