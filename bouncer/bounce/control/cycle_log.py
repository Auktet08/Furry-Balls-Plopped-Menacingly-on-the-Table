"""Per-tick log of the control loop, kept in preallocated numpy arrays (no allocation per tick, so nothing for the
garbage collector to do mid-episode) and written once at the end as a .npz.

One row per tick:
    t             tick time, control clock, s
    pose          commanded paddle pose (x, y, z, roll, pitch, yaw), base frame
    q_cmd         joint target streamed, rad
    q_actual      the arm's reported joint angles, rad (NaN when the backend had none)
    guard_flags   bouncer.robot.guard.GuardFlag bits
    backend_code  the backend's status code (xArm SDK; 0 = ok)
    bounce_idx    the predictor's bounce counter (-1 outside an episode; bouncer.bounce.tools.motion_test logs its
                  segment number)
    alpha         the mirror's alpha
    points        ball points received this tick

The q_cmd / q_actual columns are what command_path.fit_from_log needs to fit the arm's lag
(bouncer/bounce/tools/fit_lag.py).
"""

from pathlib import Path

import numpy as np

COLUMNS = {"t": 1, "pose": 6, "q_cmd": 6, "q_actual": 6, "guard_flags": 1, "backend_code": 1, "bounce_idx": 1,
           "alpha": 1, "points": 1}


class CycleLogger:
    def __init__(self, path=None, capacity=250 * 600):
        """path: where flush() writes the .npz (None: keep in memory only); capacity: rows before the log grows
        (default 10 minutes at 250 Hz)."""
        self.path = None if path is None else Path(path)
        self.n = 0
        self.data = {k: np.full((capacity, w) if w > 1 else capacity, np.nan) for k, w in COLUMNS.items()}

    def record(self, t, pose, q_cmd, q_actual, guard_flags, backend_code, bounce_idx, alpha, points):
        if self.n == len(self.data["t"]):
            self._grow()
        i, d = self.n, self.data
        d["t"][i] = t
        d["pose"][i] = pose
        d["q_cmd"][i] = q_cmd
        if q_actual is not None:
            d["q_actual"][i] = q_actual
        d["guard_flags"][i] = int(guard_flags)
        d["backend_code"][i] = backend_code
        d["bounce_idx"][i] = bounce_idx
        d["alpha"][i] = alpha
        d["points"][i] = points
        self.n += 1

    def arrays(self):
        """The rows recorded so far, as a dict of arrays."""
        return {k: v[:self.n] for k, v in self.data.items()}

    def flush(self):
        """Write the .npz (if a path was given). -> the path or None."""
        if self.path is None:
            return None
        self.path.parent.mkdir(parents=True, exist_ok=True)
        np.savez(self.path, **self.arrays())
        return self.path

    def _grow(self):
        self.data = {k: np.concatenate([v, np.full_like(v, np.nan)]) for k, v in self.data.items()}


class NullLogger:
    """Records nothing (sweeps that only need the episode summary)."""

    def record(self, *args, **kwargs):
        pass

    def flush(self):
        return None
