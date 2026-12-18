"""The mirror law's predictor on recorded real flights, against the sim's camera model on twin flights.

    .venv/bin/python -m bouncer r8-real [--takes runs/<take> ...] [--cuts 0.060 0.084 0.120] [--label r8-real-vs-sim]
    .venv/bin/python -m bouncer r8-real --pred-drag 0.131      # the predictor's fit with drag (ControlConfig.ball_drag)

The mirror runs on the current flight's fixed-g parabola (bouncer/bounce/control/mirror.py), so what decides its timing
is how well that fit, made from the frames seen up to a cut-off before the contact, predicts when the ball comes down to
the contact height. The cut-off is how long before the contact the paddle's motion is committed: about the command
path's lag plus the camera latency, and at least the 84 ms the camera loses the ball before a contact (half the
168 ms window). The sim's results already include the errors its camera model makes (noise, missing frames, stamp
jitter, one-frame alias stretches, the hidden window, drag against a fixed-g fit). So the question for the real
tracker is whether its errors are about the same.

For every flight of a recorded take (bouncer/vision/events.py run afresh on its track.csv, read only):
  - real flight: the frames from the apex event's `release` (the ball's free-flight start, after any carry by the
    hand or paddle) down to EDGE_S before the next impact's low point. Truth, as in Rapp 2011 and
    spike/r8_predict.py: the whole arc's free-g fit, where it comes down to the next impact's height (free g
    absorbs most of the drag). Two visibility rules: every frame, or none in the 84 ms after the previous contact
    (as the sim's camera).
  - sim twin: a sim ball launched from the same release state (gravity + drag, bouncer.bounce.sim.world.fly), seen
    through the sim camera model (bouncer.bounce.sim.camera.SimCamera, default CameraConfig) with its contact at the
    launch. Truth: the sim ball's own crossing of the same height.
Prediction for each cut-off d: the fixed-g arc (bouncer.bounce.control.ballistics.fit_arc, as BallPredictor fits it; g =
--pred-g, the mirror's 9.81 by default) of the frames stamped up to (truth - d), where it comes down to the contact
height, once at least PredictorConfig.min_points frames are in. With --pred-drag KD the fit is the drag arc
(ballistics.fit_drag_arc, as BallPredictor fits it when ControlConfig.ball_drag is set). Errors: time (predicted
minus true, ms; positive = the fit says later) and horizontal position (mm). (The 2026-12-14 results in results/ used
6 frames minimum, the old controller's ARC_MIN; the predictor now needs 4.)

Reading the time error against the mirror's lag-error study (docs/control-and-simulation.md, "Third pass", section 3): a
prediction late by x acts like an assumed lag x too short. The nominal drop set stays within 5 points for an
assumed lag from 20 ms short to 10 ms long, so the window is -10 ... +20 ms; position within 20 mm.

Writes a new folder under results/ (summary.json with per-take and pooled tables, flights.json per flight).
"""

import argparse
import time
from pathlib import Path

import numpy as np

from bouncer import paths
from bouncer.bounce.config import CameraConfig, PhysicsConfig, PredictorConfig
from bouncer.bounce.control.ballistics import fit_arc, fit_drag_arc
from bouncer.bounce.sim.camera import SimCamera
from bouncer.bounce.sim.world import fly
from bouncer.results import new_result_dir, write_json
from bouncer.vision import events

G = 9.81
ARC_MIN = PredictorConfig().min_points      # frames of a flight before the predictor gives a prediction
EDGE_S = 0.012                              # s; frames this close before an impact's low point are left out


CUTS = (0.060, 0.084, 0.120)                # s before the contact
HIDE_AFTER = 0.084                          # s; the sim camera's hidden time after a contact (half its window)
WINDOW_MS = (-10.0, 20.0)                   # time error the mirror tolerates (lag-error study)
POS_MM = 20.0


def tracked_takes():
    return sorted(p for p in paths.RUNS.glob("*track3d*") if (p / "track.csv").exists())


def at_height(T, P, z_hit, g_free):
    """The later time a fit to (T, P) comes down to z_hit, and its xy there; g fixed at G or fitted."""
    t0 = T[0]
    tt = T - t0
    A = np.stack([np.ones_like(tt), tt], 1)
    cx = np.linalg.lstsq(A, P[:, 0], rcond=None)[0]
    cy = np.linalg.lstsq(A, P[:, 1], rcond=None)[0]
    if g_free:
        c = np.linalg.lstsq(np.stack([np.ones_like(tt), tt, tt * tt], 1), P[:, 2], rcond=None)[0]
        a, b, c0 = c[2], c[1], c[0] - z_hit
    else:
        cz = np.linalg.lstsq(A, P[:, 2] + 0.5 * G * tt * tt, rcond=None)[0]
        a, b, c0 = -0.5 * G, cz[1], cz[0] - z_hit
    if a >= 0:
        return None
    disc = b * b - 4 * a * c0
    if disc < 0:
        return None
    s = (-b - np.sqrt(disc)) / (2 * a)
    return t0 + s, np.array([cx[0] + cx[1] * s, cy[0] + cy[1] * s])


def predict(T, P, z_hit, t_cut, g=G, kd=0.0):
    """The mirror's prediction from the frames stamped up to t_cut: (t, xy) or None. kd > 0: the fit with drag."""
    m = T <= t_cut
    if m.sum() < ARC_MIN:
        return None
    arc = fit_drag_arc(T[m], P[m], g, kd) if kd > 0 else fit_arc(T[m], P[m], g)
    t_hit = arc.descending_crossing(z_hit)
    if t_hit is None or t_hit < T[m][-1]:           # no crossing still ahead of the last frame
        return None
    return t_hit, arc.position(t_hit)[:2]


def real_flights(take):
    """(release t, release p, release v, previous contact t, next contact z, frames T, P, true t, true xy) per
    flight of a take."""
    T, P = events.read_track(str(take))
    evs = events.run_events(T, P)
    imps = [e for e in evs if e["type"] == "impact"]
    out = []
    for ap in (e for e in evs if e["type"] == "apex" and e.get("release")):
        r = ap["release"]
        nxt = [e for e in imps if e["t"] > r["t"] + 0.02]
        prv = [e for e in imps if e["t"] < r["t"]]
        if not nxt or not prv:
            continue
        imp = nxt[0]
        m = (T >= r["t"]) & (T <= imp["t_low"] - EDGE_S)          # without the frames at the contact
        if m.sum() < 20:
            continue
        truth = at_height(T[m], P[m], imp["p"][2], g_free=True)
        if truth is None:
            continue
        tt = T[m] - T[m][0]
        g_fit = -2 * np.polyfit(tt, P[m][:, 2], 2)[0]       # the whole arc's free-g fit: the g the tracker sees
        out.append({"g_fit": float(g_fit), "t_rel": r["t"], "p_rel": np.asarray(r["p"], float),
                    "v_rel": np.asarray(r["v"], float),
                    "t_prev": prv[-1]["t"], "z_hit": imp["p"][2], "T": T[m], "P": P[m],
                    "t_true": truth[0], "xy_true": truth[1]})
    return out


def twin(fl, physics, rng):
    """The sim ball launched from the real flight's release state, through the sim camera: frames (T, P) and its
    true crossing of the contact height (t, xy), with the contact at the launch."""
    dur = fl["t_true"] - fl["t_rel"] + 0.05
    T, P = fly(physics, fl["p_rel"], fl["v_rel"], dur)
    z_hit = fl["z_hit"]
    below = np.nonzero((P[1:, 2] <= z_hit) & (P[:-1, 2] > z_hit) & (np.diff(P[:, 2]) < 0))[0]
    if not len(below):
        return None
    i = below[0]
    w = (P[i, 2] - z_hit) / (P[i, 2] - P[i + 1, 2])
    t_true, xy_true = T[i] + w * (T[i + 1] - T[i]), P[i, :2] + w * (P[i + 1, :2] - P[i, :2])
    cam = SimCamera(CameraConfig(), np.zeros(3), G, rng)
    V = np.gradient(P, T, axis=0)
    for t, p, v in zip(T, P, V):
        cam.expose(t, p, v, p[2] - z_hit, T[0])      # the contact was at the launch
    frames = cam.drain(np.inf)
    if len(frames) < ARC_MIN:
        return None
    return np.array([pt.t_cap for pt in frames]), np.array([pt.p for pt in frames]), t_true, xy_true


def errors(T, P, z_hit, t_true, xy_true, cuts, g=G, kd=0.0):
    out = {}
    for d in cuts:
        r = predict(T, P, z_hit, t_true - d, g, kd)
        out[f"{d:.3f}"] = None if r is None else (1000 * (r[0] - t_true), 1000 * float(np.linalg.norm(r[1] - xy_true)))
    return out


def stats(errs):
    """Time and position error statistics over flights (None = no prediction: too few frames or no crossing)."""
    ok = [e for e in errs if e is not None]
    if not ok:
        return {"n": len(errs), "predicted": 0}
    et = np.array([e[0] for e in ok])
    ex = np.array([e[1] for e in ok])
    return {"n": len(errs), "predicted": len(ok),
            "time_ms_median": float(np.median(et)), "time_ms_p10": float(np.percentile(et, 10)),
            "time_ms_p90": float(np.percentile(et, 90)), "time_abs_ms_p90": float(np.percentile(np.abs(et), 90)),
            "time_in_window_share": float(np.mean((et >= WINDOW_MS[0]) & (et <= WINDOW_MS[1]))),
            "pos_mm_median": float(np.median(ex)), "pos_mm_p90": float(np.percentile(ex, 90)),
            "pos_within_share": float(np.mean(ex <= POS_MM))}


def study(takes, cuts, seed=0, pred_g=G, pred_drag=0.0):
    rng = np.random.default_rng(seed)
    physics = PhysicsConfig()
    per_take, flights = {}, []
    for take in takes:
        rows = []
        for fl in real_flights(take):
            T, P = fl["T"], fl["P"]
            vis = T >= fl["t_prev"] + HIDE_AFTER
            tw = twin(fl, physics, rng)
            rows.append({"take": take.name, "t_release": fl["t_rel"], "g_fit": fl["g_fit"],
                         "flight_ms": 1000 * (fl["t_true"] - fl["t_rel"]),
                         "apex_m": float(fl["v_rel"][2] ** 2 / (2 * G) + fl["p_rel"][2] - fl["z_hit"]),
                         "real": errors(T, P, fl["z_hit"], fl["t_true"], fl["xy_true"], cuts, pred_g, pred_drag),
                         "real_hidden": errors(T[vis], P[vis], fl["z_hit"], fl["t_true"], fl["xy_true"], cuts,
                                               pred_g, pred_drag),
                         "twin": None if tw is None else errors(tw[0], tw[1], fl["z_hit"], tw[2], tw[3], cuts,
                                                                pred_g, pred_drag)})
        flights += rows
        per_take[take.name] = table(rows, cuts)
    return per_take, table(flights, cuts), flights


def table(rows, cuts):
    out = {"flights": len(rows),
           "flight_ms_median": float(np.median([r["flight_ms"] for r in rows])) if rows else None,
           "apex_m_median": float(np.median([r["apex_m"] for r in rows])) if rows else None,
           "g_fit_median": float(np.median([r["g_fit"] for r in rows])) if rows else None}
    for d in cuts:
        k = f"{d:.3f}"
        out[k] = {src: stats([None if r[src] is None else r[src][k] for r in rows])
                  for src in ("real", "real_hidden", "twin")}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer r8-real", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--takes", nargs="+", type=Path, help="default: every runs/*track3d* take with a track.csv")
    ap.add_argument("--cuts", nargs="+", type=float, default=list(CUTS))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--pred-g", type=float, default=G, help="gravity the predictor assumes (the mirror: 9.81)")
    ap.add_argument("--pred-drag", type=float, default=0.0, metavar="KD",
                    help="drag the predictor's fit assumes, 1/m (ControlConfig.ball_drag; the sim's ball: 0.131); "
                         "0: the fixed-g fit")
    ap.add_argument("--label", default="r8-real-vs-sim")
    a = ap.parse_args(argv)
    takes = [Path(t).resolve() for t in a.takes] if a.takes else tracked_takes()
    t0 = time.perf_counter()
    per_take, pooled, flights = study(takes, a.cuts, a.seed, a.pred_g, a.pred_drag)
    out = new_result_dir(a.label)
    write_json(out / "summary.json", {"takes": [t.name for t in takes], "cuts_s": a.cuts, "seed": a.seed,
                                      "pred_g": a.pred_g, "pred_drag": a.pred_drag,
                                      "window_ms": WINDOW_MS, "pos_mm": POS_MM, "hide_after_s": HIDE_AFTER,
                                      "pooled": pooled, "per_take": per_take,
                                      "wall_s": time.perf_counter() - t0})
    write_json(out / "flights.json", flights)
    print(f"{pooled['flights']} flights from {len(takes)} takes; flight median {pooled['flight_ms_median']:.0f} ms, "
          f"apex median {100 * pooled['apex_m_median']:.1f} cm, whole-arc free-g fit {pooled['g_fit_median']:.2f}")
    for name, t in per_take.items():
        if t["flights"]:
            k = f"{a.cuts[1 if len(a.cuts) > 1 else 0]:.3f}"
            s = t[k]["real"]
            print(f"  {name:42s} {t['flights']:4d} flights  g {t['g_fit_median']:5.2f}  "
                  f"time ms med {s.get('time_ms_median', float('nan')):+6.1f} (cut {float(k) * 1000:.0f} ms)")
    print("cut ms  source        n   time ms med [p10, p90]  |t| p90  in -10..+20  pos mm med/p90  <=20 mm")
    for d in a.cuts:
        for src, s in pooled[f"{d:.3f}"].items():
            if not s.get("predicted"):
                print(f"{1000 * d:5.0f}   {src:12s}  {s['n']:4d}  no predictions")
                continue
            print(f"{1000 * d:5.0f}   {src:12s}  {s['predicted']:4d}  {s['time_ms_median']:+6.1f} "
                  f"[{s['time_ms_p10']:+6.1f}, {s['time_ms_p90']:+6.1f}]  {s['time_abs_ms_p90']:6.1f}   "
                  f"{100 * s['time_in_window_share']:5.1f}%     {s['pos_mm_median']:5.1f} / {s['pos_mm_p90']:5.1f}"
                  f"   {100 * s['pos_within_share']:5.1f}%")
    print(out)


if __name__ == "__main__":
    main()
