"""Takes: what the tracker saves (track.csv, raw detections, events, report, optional video), the numbers in their
report, and the offline replay of a saved take through the tracker.

A take is <runs>/<stamp>-track3d-<label>/: track.csv (t, x, y, z, vx, vy, vz, reproj_px, ok, alias), camA.npz and
camB.npz (raw 2D detections with uncorrected timestamps, the same fields as ball_bounce's left/right.npz),
events.jsonl (one bounce event per line, see bouncer/vision/events.py), report.json (with an "events" summary), and
with --video <cam>.avi and <cam>_t.npy.
"""

import json
import logging
import os
import queue
import threading
import time

import cv2
import numpy as np

from bouncer import paths
from bouncer.vision.events import BounceEvents, summarize_events
from bouncer.vision.stereo import MAXGAP, REPROJ_MAX, RUN_GAP, VEL_N, Tracker3D, best_b_delay, load_calib

log = logging.getLogger(__name__)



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
        rep["alias_share"] = {"-1": float(np.mean(al_ == -1)), "0": float(np.mean(al_ == 0)),
                              "+1": float(np.mean(al_ == 1))}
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
                acc.append(2 * C[0])
                res.append(np.sqrt(np.mean((fit - P[m]) ** 2)))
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
    return points, rep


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
    rep.update({"session": os.path.relpath(session, paths.CALIB.parent), "detect": vars(params),   # calib/<session>
                "camB_delay_ms_used": b_delay * 1000, "delay_lock": lock_info,
                "REPROJ_MAX": REPROJ_MAX, "MAXGAP": MAXGAP, "RUN_GAP": RUN_GAP, "VEL_N": VEL_N})
    with open(os.path.join(d, "report.json"), "w") as f:
        json.dump(rep, f, indent=1)
    log.info("take saved: %s\n%s", d, json.dumps(rep, indent=1))
    return rep
