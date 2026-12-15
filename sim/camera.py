"""Simulated camera stream and the live bounce-event code running on it.

The controller never sees the true ball. Each frame:
  - is exposed every 1/rate s; a share `late_frac` of frames is missing (the real bar loses ~4% of frames);
  - is stamped with uniform +/- `jitter`, and during alias stretches one frame period late (the tracker's
    one-frame stamp alias, which moves impact and apex times by up to ~6-11 ms on recorded takes);
  - is hidden while the ball is near the paddle: from `dropout_window`/2 before each contact (from the ball's
    ballistic time to reach the paddle) to `dropout_window`/2 after it. Default 168 ms, the longest
    racket-hidden contact on the recorded takes;
  - gets Gaussian position noise per axis and is expressed in a desk-like frame (z up) through the TRUE
    camera-to-robot transform, which differs from the NOMINAL one by the calibration error;
  - becomes available to the controller `latency` s after exposure (glass-to-glass latency).

Stamps don't include the latency: the tracker is assumed to subtract a measured glass-to-glass latency.

Available frames go, in order, into `spike/events.py` BounceEvents (imported from spike/, not copied), exactly as
the live tracker feeds it. Its events and the frames are handed to the controller converted to the robot frame
with the nominal transform, so a calibration error shows up as a real position error.
"""

import importlib.util
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
TAPED_TAKE = ROOT / "runs/20261213-191657-track3d-paddle-taped"


def _load_events_module():
    old = sys.dont_write_bytecode
    sys.dont_write_bytecode = True                    # spike/ stays untouched (no __pycache__ writes)
    try:
        spec = importlib.util.spec_from_file_location("spike_events", ROOT / "spike/events.py")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    finally:
        sys.dont_write_bytecode = old
    return mod


events = _load_events_module()


def rotvec_to_mat(rv):
    rv = np.asarray(rv, float)
    th = np.linalg.norm(rv)
    if th < 1e-12:
        return np.eye(3)
    k = rv / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def nominal_desk_transform(face):
    """Desk frame -> robot frame used by the controller: z up, turned 30 deg about z, origin near the bounce
    zone (an arbitrary but fixed choice, so desk and robot coordinates really differ)."""
    c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    o = np.asarray(face, float) + [0.10, -0.05, -0.10]
    return R, o


def frame_stats_from_take(take=TAPED_TAKE):
    """Noise and frame statistics of a recorded take (read only).
    Noise: per-axis sigma from the rising-arc fit residuals of the apex events, corrected for the 3 fitted
    parameters per axis (sigma = rms * sqrt(n / (n - 3)))."""
    take = Path(take)
    d = np.genfromtxt(take / "track.csv", delimiter=",", names=True)
    dt = np.diff(d["t"])
    med = float(np.median(dt))
    ok = d["ok"] == 1
    evs = [json.loads(line) for line in open(take / "events.jsonl")]
    ap = [e for e in evs if e["type"] == "apex"]
    rms = np.array([e["rms_m"] for e in ap])
    n = np.array([e["n"] for e in ap], float)
    return {"take": take.name, "frames": int(len(d)), "frame_interval_ms_median": 1000 * med,
            "late_frac": float(np.mean(dt > 1.5 * med)),
            "interval_sd_ms": float(1000 * np.std(dt[dt < 1.5 * med])),
            "alias_frac": float(np.mean(d["alias"][ok] != 0)),
            "arc_rms_mm_median": float(1000 * np.median(rms)),
            "noise_sigma_mm": float(1000 * np.median(rms * np.sqrt(n / (n - 3)))), "arcs": int(len(ap))}


class Camera:
    def __init__(self, cfg, face, g, rng):
        self.cfg, self.g, self.rng = cfg, g, rng
        self.period = 1.0 / cfg.rate
        self.R_nom, self.o_nom = nominal_desk_transform(face)
        R_err = rotvec_to_mat(np.radians(cfg.calib_rotvec_deg))
        self.R_true = self.R_nom @ R_err
        self.o_true = self.o_nom + np.asarray(cfg.calib_offset, float)
        self.next_t = rng.uniform(0, self.period)
        self.alias = False
        p_on = self.period / max(cfg.alias_stretch, self.period)          # chance per frame to leave a stretch
        self.p_off_on = p_on * cfg.alias_frac / max(1 - cfg.alias_frac, 1e-9)
        self.p_on_off = p_on
        self.pending = []           # (t_avail, stamp, p_desk)
        self.be = events.BounceEvents()
        self.n_frames = self.n_hidden = self.n_missing = 0

    # -- capture side (true world) ---------------------------------------------------------------------------
    def hidden(self, t, p, v, h_above, t_last_contact):
        """Ball near a contact: within half the dropout window after the last contact, or ballistically less than
        half the window before reaching the paddle (h_above: ball bottom above the paddle surface)."""
        w2 = 0.5 * self.cfg.dropout_window
        if w2 <= 0:
            return False
        if t_last_contact is not None and t - t_last_contact < w2:
            return True
        vz = v[2]
        if h_above <= 0:
            return True
        t_hit = (vz + math.sqrt(vz * vz + 2 * self.g * h_above)) / self.g    # time to fall h_above
        return t_hit < w2

    def tick(self, t, p, v, h_above, t_last_contact):
        """Call every physics step with the true ball state; exposes a frame when one is due."""
        if t < self.next_t:
            return
        t_exp = self.next_t
        self.next_t += self.period
        if self.rng.random() < (self.p_on_off if self.alias else self.p_off_on):
            self.alias = not self.alias
        if self.rng.random() < self.cfg.late_frac:
            self.n_missing += 1
            return
        if self.hidden(t, p, v, h_above, t_last_contact):
            self.n_hidden += 1
            return
        p_meas = np.asarray(p, float) + self.rng.normal(0, self.cfg.noise, 3)
        p_desk = self.R_true.T @ (p_meas - self.o_true)
        stamp = t_exp + self.rng.uniform(-self.cfg.jitter, self.cfg.jitter) + (self.period if self.alias else 0)
        self.pending.append((t_exp + self.cfg.latency, stamp, p_desk))
        self.n_frames += 1

    # -- controller side ----------------------------------------------------------------------------------------
    def to_robot(self, p_desk):
        return self.R_nom @ p_desk + self.o_nom

    def poll(self, t_now):
        """Frames available by t_now, in order, as (frames, events), both in the robot frame (nominal transform).
        frames: (t_avail, stamp, p). Events are spike/events.py dicts plus `t_avail`."""
        frames, evs = [], []
        while self.pending and self.pending[0][0] <= t_now:
            t_av, stamp, p_desk = self.pending.pop(0)
            frames.append((t_av, stamp, self.to_robot(p_desk)))
            for e in self.be.add(stamp, p_desk):
                evs.append(self._event_to_robot(e, t_av))
        return frames, evs

    def _event_to_robot(self, e, t_av):
        R, o = self.R_nom, self.o_nom
        e = dict(e, t_avail=t_av)
        if e["type"] == "impact":
            e["p"] = (R @ np.asarray(e["p"]) + o).tolist()
            e["v_out"] = (R @ np.asarray(e["v_out"])).tolist()
            if e["v_in"] is not None:
                e["v_in"] = (R @ np.asarray(e["v_in"])).tolist()
            if e["dxy"] is not None:
                e["dxy"] = (R[:2, :2] @ np.asarray(e["dxy"])).tolist()
        else:
            e["z"] = e["z"] + o[2]
            e["v_xy"] = (R[:2, :2] @ np.asarray(e["v_xy"])).tolist()
            e.pop("release", None)
        return e
