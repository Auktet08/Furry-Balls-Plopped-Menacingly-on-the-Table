"""Ping-pong ball tests with the real cameras: bounce timing, restitution, tracking through impact, scale check.

    .venv/bin/python spike/ball_bounce.py                    # per-camera analysis only (needs no calibration)
    .venv/bin/python spike/ball_bounce.py --baseline 0.30    # also stereo: checks the baseline against gravity

Put the bounce surface (table, or the paddle) about 1-1.5 m in front of the bar, in view of both cameras,
with a dark background behind the ball and a bright lamp on it. Then:

    b       capture the background with the ball out of view (after that only things brighter than the
            background count; set the cutoff to ~40)
    space   start a take; space again stops it, analyses it and saves it under runs/
    q       quit (saves the detector settings to config/detect_params.json)

Tests to run (each one a take of a few seconds):
    drop    drop the ball from rest, ~30 cm above the table, and let it bounce until it nearly stops.
            Gives the ball-on-table restitution three ways, and how well tracking holds through each impact.
    paddle  rest the paddle flat on the table and drop onto it. Restitution of the paddle (plan R11 preview).
    hand    bounce the ball on a hand-held paddle for ~10 s at a steady height. The period and its spread
            show the rhythm a stroke has to hold (plan R12); "ratio" is out/in speed, not restitution.

Why it needs no calibration: every number below is a ratio inside one camera's image, or a time.
    e_time   = T(n+1) / T(n)              flight times between impacts (drag makes it read ~1-2% low)
    e_height = sqrt(h(n+1) / h(n))        apex heights in px; needs the ball at a steady distance
    e_speed  = |v_out| / |v_in|           vertical image speed just after / before impact, from arc fits
Scale checks:
    Z_g      = f * g / (2 * a)            depth from the arc's curvature a (px/s^2) and gravity
    Z_size   = f * 0.020 m / radius px    depth from the ball's size
    Both use the uncalibrated focal length (933 px). If they agree, f and the timestamps are roughly right.
    With --baseline, the stereo arc gives g directly; g / 9.81 is the baseline's scale error (rough: a toe-in
    between the cameras also biases it).

Timestamps are arrival times after decode (bouncer/vision/camera.py), not exposure times. Arc fits average out their jitter.
"""

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

import _path  # noqa: F401  (the repository root on sys.path, for the bouncer package)
from bouncer.vision.camera import F_PX, HEIGHT, WIDTH, open_pair, stats_text
from bouncer.vision.detector import BallDetector, DetectParams, draw

BALL_R = 0.020
G = 9.81
RUNS = Path(__file__).resolve().parent.parent / "runs"
EDGE_S = 0.012        # drop points this close to an impact from the arc fits (contact, blur)


def to_arrays(entries):
    """[(seq, t, det)] -> dict of arrays; missing detections are NaN."""
    t = np.array([e[1] for e in entries])
    cols = {k: np.full(len(entries), np.nan) for k in ("u", "v", "r", "circ")}
    for i, (_, _, d) in enumerate(entries):
        if d is not None:
            cols["u"][i], cols["v"][i], cols["r"][i], cols["circ"][i] = d.u, d.v, d.r, d.circ
    return {"t": t, **cols}


def find_impacts(t, v):
    """Indexes (into the detected samples) where the ball stops falling and starts rising: v is image row,
    down positive, so an impact is a local maximum of v with falling before and rising after."""
    n = len(v)
    idx = []
    for i in range(2, n - 2):
        if v[i] >= v[i - 1] and v[i] >= v[i + 1] and v[i - 2] < v[i] and v[i + 2] < v[i]:
            fall = (v[i] - v[i - 2]) / max(t[i] - t[i - 2], 1e-4)
            rise = (v[i] - v[i + 2]) / max(t[i + 2] - t[i], 1e-4)
            if fall > 50 and rise > 50:  # px/s: ignore jitter at the top of an arc
                if idx and t[i] - t[idx[-1]] < 0.05:
                    if v[i] > v[idx[-1]]:
                        idx[-1] = i
                    continue
                idx.append(i)
    return idx


def fit_arcs(t, v, impacts):
    """Quadratic v(t) per flight between impacts. Returns [(t0, t1, coeffs, n_points)]."""
    bounds = [t[0] - 1.0] + [t[i] for i in impacts] + [t[-1] + 1.0]
    arcs = []
    for a, b in zip(bounds, bounds[1:]):
        m = (t > a + EDGE_S) & (t < b - EDGE_S)
        if m.sum() < 8 or t[m][-1] - t[m][0] < 0.05:
            arcs.append(None)
            continue
        c = np.polyfit(t[m] - t[m][0], v[m], 2)
        arcs.append((t[m][0], t[m][-1], c, int(m.sum())))
    return arcs


def poly_at(arc, tt):
    t0, _, c, _ = arc
    return np.polyval(c, tt - t0)


def dpoly_at(arc, tt):
    t0, _, c, _ = arc
    return np.polyval(np.polyder(c), tt - t0)


def impact_between(a, b, t_guess):
    """Time where arc a (falling) meets arc b (rising), the root nearest the detected impact."""
    ca = np.polyval(np.poly1d(a[2]), np.poly1d([1, -a[0]]))  # shift both to absolute time
    cb = np.polyval(np.poly1d(b[2]), np.poly1d([1, -b[0]]))
    roots = np.roots((ca - cb).coeffs) if (ca - cb).order > 0 else []
    roots = [r.real for r in np.atleast_1d(roots) if abs(r.imag) < 1e-9 and abs(r.real - t_guess) < 0.03]
    return min(roots, key=lambda r: abs(r - t_guess)) if roots else t_guess


def analyse_camera(name, entries):
    d = to_arrays(entries)
    t = d["t"]
    out = {"camera": name, "frames": len(t)}
    if len(t) < 10:
        out["error"] = "too few frames"
        return out
    dt = np.diff(t) * 1000
    med = float(np.median(dt))
    out.update(fps=round((len(t) - 1) / (t[-1] - t[0]), 1), dt_med_ms=round(med, 2),
               dt_max_ms=round(float(dt.max()), 1), late_frames=int((dt > 1.5 * med).sum()))
    ok = ~np.isnan(d["v"])
    out["detected_pct"] = round(100 * ok.mean(), 1)
    if ok.sum() < 20:
        out["error"] = "ball found in too few frames (check the cutoff and background)"
        return out
    td, vd, rd, cd = t[ok], d["v"][ok], d["r"][ok], d["circ"][ok]
    z_size = F_PX * BALL_R / np.median(rd)
    out["radius_px_median"] = round(float(np.median(rd)), 1)
    out["Z_size_m"] = round(float(z_size), 3)

    impacts = find_impacts(td, vd)
    arcs = fit_arcs(td, vd, impacts)
    out["impacts"] = len(impacts)

    # Per arc: curvature -> depth from gravity, apex.
    zg = []
    for a in arcs:
        if a is not None and a[2][0] > 0:
            zg.append(F_PX * G / (2 * a[2][0]))
    if zg:
        out["Z_g_m_median"] = round(float(np.median(zg)), 3)
        out["Z_g_over_Z_size"] = round(float(np.median(zg) / z_size), 3)

    # Per impact: precise time, level, speed in and out.
    imp = []
    for k, i in enumerate(impacts):
        a, b = arcs[k], arcs[k + 1]
        if a is None or b is None:
            imp.append(None)
            continue
        ti = impact_between(a, b, td[i])
        v_in, v_out = float(dpoly_at(a, ti)), float(dpoly_at(b, ti))
        # tracking through contact: fraction of frames within +-20 ms that have the ball
        win = (t > ti - 0.02) & (t < ti + 0.02)
        imp.append({"t": float(ti), "level_px": float(poly_at(a, ti)), "v_in": v_in, "v_out": v_out,
                    "coverage": float(ok[win].mean()) if win.any() else 0.0})

    rows = []
    for k in range(1, len(impacts)):
        p, q = imp[k - 1], imp[k]
        arc = arcs[k]
        if p is None or q is None or arc is None:
            continue
        t_apex = arc[0] - arc[2][1] / (2 * arc[2][0])
        h = (p["level_px"] + q["level_px"]) / 2 - float(poly_at(arc, t_apex))
        rows.append({"T": q["t"] - p["t"], "h_px": h})
    ratios = []
    for k in range(1, len(rows)):
        ratios.append({"e_time": rows[k]["T"] / rows[k - 1]["T"],
                       "e_height": float(np.sqrt(max(rows[k]["h_px"], 0) / rows[k - 1]["h_px"]))
                       if rows[k - 1]["h_px"] > 0 else float("nan")})
    e_speed = [abs(x["v_out"] / x["v_in"]) for x in imp if x and abs(x["v_in"]) > 1]

    m_per_px = z_size / F_PX
    out["flights"] = [{"T_s": round(r["T"], 4), "apex_px": round(r["h_px"], 1),
                       "apex_cm": round(100 * r["h_px"] * m_per_px, 1)} for r in rows]
    out["per_impact"] = [None if x is None else
                         {"t": round(x["t"] - t[0], 4), "v_in_mps": round(x["v_in"] * m_per_px, 2),
                          "v_out_mps": round(-x["v_out"] * m_per_px, 2), "coverage_pct": round(100 * x["coverage"])}
                         for x in imp]
    if ratios:
        out["e_time"] = summary([r["e_time"] for r in ratios])
        out["e_height"] = summary([r["e_height"] for r in ratios])
    if e_speed:
        out["e_speed"] = summary(e_speed)
    if len(rows) >= 2:
        T = np.array([r["T"] for r in rows])
        out["period_s"] = {"mean": round(float(T.mean()), 4), "std": round(float(T.std()), 4),
                           "cv_pct": round(float(100 * T.std() / T.mean()), 1)}
    # Motion blur: roundness at the fastest detected speeds vs the slowest.
    speed = np.abs(np.gradient(vd, td))
    if len(speed) > 20:
        fast, slow = speed > np.percentile(speed, 90), speed < np.percentile(speed, 30)
        out["roundness_fast_vs_slow"] = [round(float(np.median(cd[fast])), 2), round(float(np.median(cd[slow])), 2)]
    v_ins = [x["v_in"] for x in imp if x]
    if v_ins:
        out["max_speed_mps"] = round(float(max(v_ins) * m_per_px), 2)  # fastest arrival at an impact
    return out


def summary(xs):
    xs = np.array([x for x in xs if np.isfinite(x)])
    if not len(xs):
        return None
    return {"median": round(float(np.median(xs)), 3), "min": round(float(xs.min()), 3),
            "max": round(float(xs.max()), 3), "n": int(len(xs))}


def analyse_stereo(left, right, baseline):
    """Triangulate (side-by-side pinhole, as stereo.py), fit vertical arcs in metres, return g."""
    L, R = to_arrays(left), to_arrays(right)
    okr = ~np.isnan(R["u"])
    if okr.sum() < 20:
        return {"error": "right camera found the ball in too few frames"}
    tr, ur, vr = R["t"][okr], R["u"][okr], R["v"][okr]
    pts = []
    for t, u, v in zip(L["t"], L["u"], L["v"]):
        if np.isnan(u):
            continue
        j = np.searchsorted(tr, t)
        if j == 0 or j >= len(tr) or tr[j] - tr[j - 1] > 0.030:
            continue
        a = (t - tr[j - 1]) / (tr[j] - tr[j - 1])
        u2, v2 = ur[j - 1] + a * (ur[j] - ur[j - 1]), vr[j - 1] + a * (vr[j] - vr[j - 1])
        disp = u - u2
        if disp <= 1:
            continue
        Z = F_PX * baseline / disp
        Y = ((v + v2) / 2 - HEIGHT / 2) * Z / F_PX
        pts.append((t, Y, Z))
    if len(pts) < 20:
        return {"error": f"only {len(pts)} stereo points (negative disparity? swapped cameras?)"}
    p = np.array(pts)
    impacts = find_impacts(p[:, 0], p[:, 1] * F_PX)  # find_impacts thresholds are in px/s
    arcs = fit_arcs(p[:, 0], p[:, 1], impacts)
    gs = [2 * a[2][0] for a in arcs if a is not None and a[2][0] > 0]
    out = {"points": len(p), "Z_median_m": round(float(np.median(p[:, 2])), 3)}
    if gs:
        g = float(np.median(gs))
        out.update(g_fit=round(g, 2), baseline_suggested_m=round(baseline * G / g, 3))
    return out


def print_report(rep):
    print("\n==== take", rep["name"], f"({rep['duration_s']:.1f} s) ====")
    for c in rep["cameras"]:
        print(f"\n[{c['camera']}] {c.get('fps')} fps, late frames {c.get('late_frames')}, "
              f"max gap {c.get('dt_max_ms')} ms, ball found in {c.get('detected_pct')}% of frames")
        if "error" in c:
            print("  ", c["error"])
            continue
        print(f"  radius {c['radius_px_median']} px -> Z_size {c['Z_size_m']} m;  "
              f"Z_g {c.get('Z_g_m_median')} m  (ratio {c.get('Z_g_over_Z_size')}, want ~1.0)")
        print(f"  impacts found: {c['impacts']}")
        for k in ("e_time", "e_height", "e_speed"):
            if c.get(k):
                s = c[k]
                print(f"  {k:9s} median {s['median']:.3f}  (min {s['min']:.3f}, max {s['max']:.3f}, n {s['n']})")
        if c.get("period_s"):
            p = c["period_s"]
            print(f"  period    mean {p['mean']:.3f} s, std {p['std']*1000:.1f} ms ({p['cv_pct']}%)")
        for f in c.get("flights", [])[:12]:
            print(f"    flight {f['T_s']:.3f} s  apex {f['apex_px']:6.1f} px ~ {f['apex_cm']:5.1f} cm")
        cov = [x["coverage_pct"] for x in c.get("per_impact", []) if x]
        if cov:
            print(f"  tracking within +-20 ms of impact: median {int(np.median(cov))}%, worst {min(cov)}%")
        if c.get("roundness_fast_vs_slow"):
            fr, sr = c["roundness_fast_vs_slow"]
            print(f"  roundness fast {fr} vs slow {sr} (a big drop = motion blur)")
        if c.get("max_speed_mps"):
            print(f"  fastest impact ~{c['max_speed_mps']} m/s")
    if rep.get("stereo"):
        s = rep["stereo"]
        print("\n[stereo]", s.get("error") or
              f"{s['points']} points, Z {s['Z_median_m']} m, g fit {s.get('g_fit')} m/s^2 "
              f"-> baseline that would give 9.81: {s.get('baseline_suggested_m')} m")
    print()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cams", type=int, nargs=2, help="OpenCV indexes, left then right (default: auto)")
    ap.add_argument("--baseline", type=float, help="lens-to-lens distance, m; enables the stereo check")
    ap.add_argument("--label", default="take", help="name prefix for saved takes, e.g. drop, paddle, hand")
    args = ap.parse_args()

    params = DetectParams.load()
    detectors = {}

    def factory(i):
        detectors[i] = BallDetector(params)
        return lambda gray: detectors[i](gray)[0]

    cams = open_pair(args.cams, process_factory=factory, history_len=120 * 120)  # up to ~2 min per take
    names = ["left", "right"]
    win = "ball_bounce (b background, space start/stop take, q quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.createTrackbar("cutoff", win, params.thresh, 255, lambda x: setattr(params, "thresh", x))
    rec_t0 = None
    n_take = 0
    try:
        while True:
            views = []
            now = time.perf_counter()
            for c in cams:
                _, _, gray, det = c.latest()
                if gray is None:
                    gray = np.zeros((HEIGHT, WIDTH), np.uint8)
                v = cv2.cvtColor(cv2.resize(gray, None, fx=0.5, fy=0.5), cv2.COLOR_GRAY2BGR)
                for _, t, d in c.history_since(0)[-60:]:  # trail of the last ~0.5 s
                    if d is not None and now - t < 0.5:
                        cv2.circle(v, (int(d.u / 2), int(d.v / 2)), 2, (0, 200, 255), -1)
                draw(v, det, 0.5)
                bg = "  bg" if detectors[c.index].background is not None else "  NO BG (press b)"
                cv2.putText(v, stats_text(c) + bg, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                views.append(v)
            img = np.hstack(views)
            if rec_t0 is not None:
                cv2.putText(img, f"REC {now - rec_t0:4.1f} s", (10, img.shape[0] - 15),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
            cv2.imshow(win, img)
            key = cv2.waitKey(15) & 0xFF
            if key == ord("b"):
                for c in cams:
                    detectors[c.index].set_background(c.latest()[2])
                print("background captured")
            elif key == ord("n"):
                for dd in detectors.values():
                    dd.set_background(None)
            elif key == ord(" "):
                if rec_t0 is None:
                    rec_t0 = time.perf_counter()
                    print("recording...")
                else:
                    t1 = time.perf_counter()
                    takes = [[e for e in c.history_since(0) if rec_t0 <= e[1] <= t1] for c in cams]
                    n_take += 1
                    name = f"{time.strftime('%Y%m%d-%H%M%S')}-{args.label}{n_take}"
                    rep = {"name": name, "duration_s": t1 - rec_t0, "detector": vars(params).copy(),
                           "cameras": [analyse_camera(nm, tk) for nm, tk in zip(names, takes)]}
                    if args.baseline:
                        rep["stereo"] = analyse_stereo(takes[0], takes[1], args.baseline)
                        rep["baseline_m"] = args.baseline
                    print_report(rep)
                    out = RUNS / name
                    out.mkdir(parents=True, exist_ok=True)
                    (out / "report.json").write_text(json.dumps(rep, indent=2, default=float) + "\n")
                    for nm, tk in zip(names, takes):
                        np.savez(out / f"{nm}.npz", **to_arrays(tk))
                    print("saved", out)
                    rec_t0 = None
            elif key == ord("q"):
                break
    finally:
        params.save()
        for c in cams:
            c.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
