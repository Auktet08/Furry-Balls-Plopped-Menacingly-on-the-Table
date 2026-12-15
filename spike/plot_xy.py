"""Top-down (x, y) view of a take: the real ball (orange) against the simulated ball (white), every flight.

    .venv/bin/python spike/plot_xy.py runs/<take> [--drag-cd 0.47] [--out x.png]

Same sim as render_take.py's default: launched at each apex event's `release` state, gravity 9.81 + quadratic
drag, flight ends at the next impact's low point or after 1.5 periods. Integrated here in numpy (no MuJoCo; a free
ball under gravity + drag is all MuJoCo did). z is ignored in the drawing: only the horizontal error shows.

Left: all flights over the desk, one orange/white pair per flight, dot at each flight's end (white dot = where the
sim lands, orange = the real ball). Right: horizontal |sim - real| at each real apex, per bounce.
"""

import argparse
import json
import os

import cv2
import numpy as np

BALL_R, BALL_M, RHO_AIR, G = 0.020, 0.0027, 1.2, 9.81
ORANGE, WHITE, GREY = (40, 150, 255), (235, 235, 235), (110, 110, 110)


def simulate(p0, v0, dur, k_over_m, dt=0.0005):
    p, v = np.array(p0, float), np.array(v0, float)
    out = [p.copy()]
    for _ in range(int(dur / dt)):
        a = np.array([0, 0, -G]) - k_over_m * np.linalg.norm(v) * v
        v = v + a * dt
        p = p + v * dt
        out.append(p.copy())
    return np.arange(len(out)) * dt, np.array(out)


def text(img, s, xy, scale=0.5, color=(220, 220, 220), thick=1):
    cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--drag-cd", type=float, default=0.47)
    ap.add_argument("--out", help="default <run>/xy_topdown.png")
    a = ap.parse_args()
    run = a.run.rstrip("/")
    d = np.genfromtxt(os.path.join(run, "track.csv"), delimiter=",", names=True)
    d = d[d["ok"] == 1]
    T, P = d["t"], np.stack([d["x"], d["y"], d["z"]], 1)
    evs = [json.loads(l) for l in open(os.path.join(run, "events.jsonl"))]
    imps = [e for e in evs if e["type"] == "impact"]
    apxs = [e for e in evs if e["type"] == "apex" and "release" in e]
    period = np.median([e["period"] for e in imps if e["period"]])
    k_over_m = 0.5 * RHO_AIR * a.drag_cd * np.pi * BALL_R ** 2 / BALL_M

    flights = []
    for ap_ in apxs:
        r = ap_["release"]
        nxt = [e["t_low"] for e in imps if e["t"] > r["t"] + 0.02]
        t_end = min(r["t"] + 1.5 * period, nxt[0] if nxt else np.inf)
        ts, sp = simulate(r["p"], r["v"], t_end - r["t"], k_over_m)
        ts += r["t"]
        m = (T >= r["t"]) & (T <= t_end)
        if m.sum() < 5:
            continue
        real = P[m]
        sim_at = np.stack([np.interp(T[m], ts, sp[:, i]) for i in range(3)], 1)
        ia = int(np.argmin(np.abs(T[m] - ap_["t"])))
        flights.append(dict(t=r["t"], real=real, sim=sp, err_xy=sim_at[:, :2] - real[:, :2], apex_i=ia,
                            apex_err=np.linalg.norm(sim_at[ia, :2] - real[ia, :2])))

    allxy = np.concatenate([np.concatenate([f["real"][:, :2], f["sim"][:, :2]]) for f in flights])
    lo, hi = np.percentile(allxy, 0.5, 0), np.percentile(allxy, 99.5, 0)
    span = max(hi - lo) * 1.1
    mid = (lo + hi) / 2
    S, M = 900, 70                      # panel size, margin
    px_per_m = (S - 2 * M) / span

    def px(xy):                        # desk x right, y up
        q = (np.asarray(xy) - mid) * px_per_m
        return np.stack([S / 2 + q[..., 0], S / 2 - q[..., 1]], -1).astype(np.int32)

    L = np.full((S, S, 3), 28, np.uint8)
    # grid every 5 cm
    for g in np.arange(np.floor((mid[0] - span / 2) / .05) * .05, mid[0] + span / 2, .05):
        x = int(px([g, mid[1]])[0]); cv2.line(L, (x, M), (x, S - M), (50, 50, 50), 1)
        text(L, f"{g * 100:.0f}", (x - 10, S - M + 18), 0.4, GREY)
    for g in np.arange(np.floor((mid[1] - span / 2) / .05) * .05, mid[1] + span / 2, .05):
        y = int(px([mid[0], g])[1]); cv2.line(L, (M, y), (S - M, y), (50, 50, 50), 1)
        text(L, f"{g * 100:.0f}", (M - 35, y + 4), 0.4, GREY)
    for f in flights:
        cv2.polylines(L, [px(f["sim"][:, :2])], False, WHITE, 1, cv2.LINE_AA)
        cv2.polylines(L, [px(f["real"][:, :2])], False, ORANGE, 2, cv2.LINE_AA)
    for f in flights:                  # apex markers + the error between them
        pr, ps = px(f["real"][f["apex_i"], :2]), px(f["real"][f["apex_i"], :2] + f["err_xy"][f["apex_i"]])
        cv2.line(L, tuple(pr), tuple(ps), (90, 90, 220), 1, cv2.LINE_AA)
        cv2.circle(L, tuple(ps), 3, WHITE, -1, cv2.LINE_AA)
        cv2.circle(L, tuple(pr), 3, ORANGE, -1, cv2.LINE_AA)
    text(L, f"Top-down x, y (cm, desk frame): {os.path.basename(run)}", (M, 30), 0.55)
    text(L, "ORANGE = real ball   WHITE = sim (launched at release)   dots = at the real apex, red line = xy error",
         (M, 52), 0.42)

    # right panel: apex xy error per bounce
    R = np.full((S, S, 3), 28, np.uint8)
    errs = np.array([f["apex_err"] for f in flights]) * 1000
    ymax = max(10, np.ceil(errs.max() / 5) * 5)
    x0, x1, y0, y1 = M, S - M, S - M, M + 40
    for g in np.arange(0, ymax + 1, 2 if ymax <= 20 else 5):
        y = int(y0 - g / ymax * (y0 - y1)); cv2.line(R, (x0, y), (x1, y), (50, 50, 50), 1)
        text(R, f"{g:.0f}", (x0 - 30, y + 4), 0.4, GREY)
    pts = [(int(x0 + i / max(1, len(errs) - 1) * (x1 - x0)), int(y0 - min(e, ymax) / ymax * (y0 - y1)))
           for i, e in enumerate(errs)]
    cv2.polylines(R, [np.array(pts, np.int32)], False, (90, 90, 220), 1, cv2.LINE_AA)
    for p in pts:
        cv2.circle(R, p, 3, (120, 120, 255), -1, cv2.LINE_AA)
    med = np.median(errs)
    ym = int(y0 - med / ymax * (y0 - y1)); cv2.line(R, (x0, ym), (x1, ym), (0, 200, 255), 1, cv2.LINE_AA)
    text(R, f"median {med:.1f} mm", (x1 - 130, ym - 6), 0.45, (0, 200, 255))
    text(R, "Horizontal |sim - real| at each apex (mm)", (M, 30), 0.55)
    text(R, f"{len(errs)} flights, median {med:.1f} mm, p90 {np.percentile(errs, 90):.1f} mm, "
            f"max {errs.max():.1f} mm   (drag Cd {a.drag_cd:g})", (M, 52), 0.42)
    text(R, "bounce #", (x1 - 70, y0 + 35), 0.4, GREY)
    for i in range(0, len(errs), 20):
        text(R, str(i), (pts[i][0] - 5, y0 + 18), 0.4, GREY)

    out = a.out or os.path.join(run, "xy_topdown.png")
    cv2.imwrite(out, np.hstack([L, R]))

    # zoomed flights: 6 x 4 tiles, the 8 worst apex errors + 16 spread through the take, each on its own scale
    worst = list(np.argsort(errs)[::-1][:8])
    rest = [i for i in np.linspace(0, len(flights) - 1, 24).astype(int) if i not in worst][:16]
    pick = sorted(worst + rest)
    TW, TH, cols = 300, 300, 6
    Z = np.full((TH * ((len(pick) + cols - 1) // cols) + 50, TW * cols, 3), 28, np.uint8)
    text(Z, "Single flights, zoomed (each tile its own scale; bar = 1 cm). ORANGE real, WHITE sim, "
            "dots at the real apex. Red title = one of the 8 worst.", (10, 30), 0.55)
    for n, i in enumerate(pick):
        f = flights[i]
        ox, oy = (n % cols) * TW, 50 + (n // cols) * TH
        xy = np.concatenate([f["real"][:, :2], f["sim"][:, :2]])
        c, sp = (xy.min(0) + xy.max(0)) / 2, max(np.ptp(xy, 0).max(), 0.01) * 1.15
        k = (TW - 40) / sp
        q = lambda v: np.stack([ox + TW / 2 + (v[..., 0] - c[0]) * k, oy + TH / 2 + 10 - (v[..., 1] - c[1]) * k],
                               -1).astype(np.int32)
        cv2.rectangle(Z, (ox + 4, oy + 4), (ox + TW - 4, oy + TH - 4), (45, 45, 45), 1)
        cv2.polylines(Z, [q(f["sim"][:, :2])], False, WHITE, 1, cv2.LINE_AA)
        cv2.polylines(Z, [q(f["real"][:, :2])], False, ORANGE, 2, cv2.LINE_AA)
        r_ = f["real"][f["apex_i"], :2]
        cv2.circle(Z, tuple(q(r_ + f["err_xy"][f["apex_i"]])), 4, WHITE, -1, cv2.LINE_AA)
        cv2.circle(Z, tuple(q(r_)), 4, ORANGE, -1, cv2.LINE_AA)
        cv2.line(Z, (ox + 14, oy + TH - 16), (ox + 14 + int(0.01 * k), oy + TH - 16), GREY, 2)
        text(Z, f"#{i}  apex xy err {f['apex_err'] * 1000:.1f} mm", (ox + 12, oy + 24), 0.45,
             (120, 120, 255) if i in worst else (220, 220, 220))
    out2 = out.replace(".png", "_zoom.png")
    cv2.imwrite(out2, Z)
    print(out2)
    print(out, f"flights={len(flights)} apex_xy_err_mm median={med:.1f} p90={np.percentile(errs, 90):.1f}")


if __name__ == "__main__":
    main()
