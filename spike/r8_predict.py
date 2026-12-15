"""R8: impact-prediction error against frames seen (Rapp 2011, Fig. 6), on a recorded take.

    .venv/bin/python spike/r8_predict.py runs/<take> [--pred fixed|free] [--out r8_predict.json]

For each flight (an apex event's `release` to the next impact's low point), predict the next impact from only the
first N tracked points after release, and compare with a fit to the whole arc (the ground truth, as in Rapp).
Impact = the later time the arc reaches the next impact event's height. Errors: horizontal position (mm),
velocity (m/s, 3D), time (ms). Prints a table and Rapp's Fig. 6 values, which were read off the plot by eye.

Model, both for the prediction and the ground truth: x, y linear in t, z a parabola.
  --pred fixed   g = 9.81 in the prediction (Rapp's "naive" model)
  --pred free    g fitted too (the R7 predictor in the plan: free g soaks up most of the drag). Needs N >= 4.
The ground truth is always the whole-arc fit with g free.

Rapp's setting differs from ours: there, the first throw from a person (~1 m arcs, 60 Hz), predicted with a drag +
spin model and an unscented Kalman filter, against a drag + spin ground truth. Compare by time seen, not frame count
(their N = 15 is 250 ms).

Writes <take>/r8_predict.json (or --out, inside the take folder). Never overwrites: adds -2, -3... if it exists.
"""

import argparse
import json
import os

import numpy as np

G = 9.81
NS = [3, 4, 5, 8, 10, 15, 20, 25, 30, 40]
# Rapp 2011 Fig. 6, read by eye: N (60 Hz) -> (pos median m, pos mean m, speed median m/s, speed mean m/s)
RAPP = {"naive (red)": {5: (0.11, 0.15, 0.55, 0.57), 15: (0.085, 0.11, 0.53, 0.55), 30: (0.05, 0.07, 0.45, 0.46)},
        "drag+spin, UKF (green)": {5: (0.10, 0.13, 0.18, 0.29), 15: (0.02, 0.035, 0.085, 0.14),
                                   30: (0.01, 0.02, 0.085, 0.10)}}


def fit(t, p, g_free):
    A = np.stack([np.ones_like(t), t], 1)
    cx = np.linalg.lstsq(A, p[:, 0], rcond=None)[0]
    cy = np.linalg.lstsq(A, p[:, 1], rcond=None)[0]
    if g_free:
        c = np.linalg.lstsq(np.stack([np.ones_like(t), t, t ** 2], 1), p[:, 2], rcond=None)[0]
        cz, g = c[:2], -2 * c[2]
    else:
        cz, g = np.linalg.lstsq(A, p[:, 2] + 0.5 * G * t ** 2, rcond=None)[0], G
    return cx, cy, cz, g


def at_height(c, zi):
    """The later time z(t) = zi, and the xy position and velocity there; None if the arc never gets there."""
    cx, cy, cz, g = c
    if g <= 0:
        return None
    a, b, cc = -0.5 * g, cz[1], cz[0] - zi
    disc = b * b - 4 * a * cc
    if disc < 0:
        return None
    t = (-b - np.sqrt(disc)) / (2 * a)
    return t, np.array([cx[0] + cx[1] * t, cy[0] + cy[1] * t]), np.array([cx[1], cy[1], cz[1] - g * t])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--pred", choices=("fixed", "free"), default="fixed")
    ap.add_argument("--out", default="r8_predict.json")
    a = ap.parse_args()
    run = a.run.rstrip("/")
    d = np.genfromtxt(os.path.join(run, "track.csv"), delimiter=",", names=True)
    d = d[d["ok"] == 1]
    T, P = d["t"], np.stack([d["x"], d["y"], d["z"]], 1)
    hz = 1 / np.median(np.diff(T))
    evs = [json.loads(l) for l in open(os.path.join(run, "events.jsonl"))]
    imps = [e for e in evs if e["type"] == "impact"]
    apxs = [e for e in evs if e["type"] == "apex" and "release" in e]

    res, flights, durs = {n: [] for n in NS}, 0, []
    for ap_ in apxs:
        r = ap_["release"]
        nxt = [e for e in imps if e["t"] > r["t"] + 0.02]
        if not nxt:
            continue
        imp = nxt[0]
        m = (T >= r["t"]) & (T <= imp["t_low"])
        t, p = T[m] - r["t"], P[m]
        if len(t) < 20:
            continue
        gt = at_height(fit(t, p, True), imp["p"][2])
        if gt is None:
            continue
        flights += 1
        durs.append(gt[0])
        for n in NS:
            if n >= len(t) - 3 or (a.pred == "free" and n < 4):
                continue
            pr = at_height(fit(t[:n], p[:n], a.pred == "free"), imp["p"][2])
            if pr is None:          # predicted arc never comes down to the impact height: counted as a miss
                res[n].append((np.nan, np.nan, np.nan, t[n - 1]))
                continue
            res[n].append((np.linalg.norm(pr[1] - gt[1]), np.linalg.norm(pr[2] - gt[2]), abs(pr[0] - gt[0]),
                           t[n - 1]))

    print(f"{os.path.basename(run)}: {flights} flights, {hz:.0f} Hz, flight median {np.median(durs) * 1000:.0f} ms, "
          f"prediction g {a.pred}")
    print("  N  seen(ms)  pos err mm med/mean   speed err m/s med/mean   time err ms med   no-impact")
    rows = []
    for n in NS:
        x = np.array(res[n])
        if not len(x):
            continue
        ok = ~np.isnan(x[:, 0])
        row = dict(N=n, seen_ms=float(np.median(x[:, 3]) * 1000), n=int(len(x)), no_impact=int((~ok).sum()),
                   pos_mm_median=float(np.median(x[ok, 0]) * 1000), pos_mm_mean=float(x[ok, 0].mean() * 1000),
                   speed_median=float(np.median(x[ok, 1])), speed_mean=float(x[ok, 1].mean()),
                   time_ms_median=float(np.median(x[ok, 2]) * 1000))
        rows.append(row)
        print(f" {n:2d}  {row['seen_ms']:6.0f}    {row['pos_mm_median']:6.1f} / {row['pos_mm_mean']:6.1f}"
              f"        {row['speed_median']:.3f} / {row['speed_mean']:.3f}           {row['time_ms_median']:5.1f}"
              f"        {row['no_impact']}")
    print("Rapp 2011 Fig. 6 (60 Hz, read by eye): N  seen(ms)  pos mm med/mean  speed m/s med/mean")
    for name, vals in RAPP.items():
        for n, (pm, pa, sm, sa) in vals.items():
            print(f"  {name:24s} {n:2d}  {n / 60 * 1000:4.0f}   {pm * 1000:4.0f} / {pa * 1000:4.0f}   "
                  f"{sm:.2f} / {sa:.2f}")

    out = os.path.join(run, os.path.basename(a.out))
    base, ext = os.path.splitext(out)
    k = 2
    while os.path.exists(out):
        out, k = f"{base}-{k}{ext}", k + 1
    json.dump(dict(take=os.path.basename(run), pred_g=a.pred, hz=hz, flights=flights,
                   flight_ms_median=float(np.median(durs) * 1000), rows=rows,
                   rapp_fig6_by_eye={k_: {str(n): v for n, v in vv.items()} for k_, vv in RAPP.items()}),
              open(out, "w"), indent=1)
    print(out)


if __name__ == "__main__":
    main()
