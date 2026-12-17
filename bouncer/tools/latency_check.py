"""Camera latency: how long after the screen changes does a frame showing it get its timestamp (plan R2).

    python -m bouncer latency-check                          # 20 s of flashes, both cameras
    python -m bouncer latency-check --seconds 40 --display-ms 12
    python -m bouncer latency-check --analyze runs/<time>-latency [--display-ms 12]

Turn the laptop so both cameras see its screen (any part of the image will do; the screen does not have to fill
it), then run. A full-screen window flips between black and white at random intervals of 0.25-0.45 s, and the
laptop clock (time.perf_counter, the clock bouncer/vision/camera.py stamps frames with) records each flip. Each camera's
frames are shrunk to 64x40 thumbnails and kept with their stamps. Afterwards the pixels that follow the flashes are
found automatically, and each flip is matched with the first frame that shows it (brightness past half-way).

What the delay d = (frame stamp - flip time) contains:

    d = display delay + exposure phase + glass-to-stamp latency

  - display delay: from the flip call returning to the panel lighting up (compositor, scan-out, pixel response).
    Not measured here; pass an estimate with --display-ms (on a 144-165 Hz laptop panel roughly 8-20 ms). With
    the default 0 the latency below is an upper bound.
  - exposure phase: the first frame to show the change has its exposure midpoint 0 to 1 frame interval after
    the panel changed, half an interval on average.
  - glass-to-stamp latency L: exposure midpoint to the stamp the camera module takes after decode. This is what the
    sim's camera.latency stands for, and what `bouncer send --stamp-latency-ms` takes off the stamps.

So L ~ median(d) - interval/2 - display delay, and min(d) - display delay is a second, best-case reading. The
spread p90 - p10 should be close to one frame interval; much wider means jitter in the pipeline or the display.

Saves runs/<time>-latency/: flips.csv (t_before, t_after, level), <cam>_t.npy, <cam>_thumbs.npy, report.json.
"""

import argparse
import csv
import json
import random
import time
from pathlib import Path

import numpy as np

from bouncer import paths

THUMB = (64, 40)       # thumbnail width, height


def signal_from_thumbs(thumbs):
    """Mean brightness over the pixels that follow the flashes (the screen), per frame. -> (signal, n_px)

    A screen pixel's brightness swings between two levels over the take, so its standard deviation is high. The
    mask keeps pixels with at least half the swing of the strongest ones, however little of the image they cover."""
    th = np.asarray(thumbs, np.float32).reshape(len(thumbs), -1)
    std = th.std(axis=0)
    mask = std >= 0.5 * np.percentile(std, 99.5)
    return th[:, mask].mean(axis=1), int(mask.sum())


BEFORE_S = 0.05        # frames stamped this long before a flip give the old level
SETTLED_S = 0.15       # frames stamped from this long after a flip to the next flip give the new level


def edge_delays(flip_t, flip_level, t, signal, min_contrast=10.0, min_step=0.5):
    """Delay from each flip to the first frame past half-way from the old level to the new one.

    flip_t, flip_level: flip times (s) and the level shown from then on (1 white, 0 black), in time order.
    t, signal: frame stamps and per-frame brightness. -> dict with delays (s) for rising and falling edges, the
    levels used and how many flips were not seen.

    Each flip is judged on its own frames: the old level from the frames just before it, the new one from the
    frames after it has settled, and the half-way point between those two. That keeps auto exposure drifting the
    levels from moving the threshold. A flip counts as not seen (and is skipped) when the step between the two
    levels is under min_step of the camera's whole range, or is the wrong way: on the 2026-12-16 run the window
    showed nothing for its first 9 s, and those flips had matched frames 1-8 ms after them."""
    t = np.asarray(t, float)
    s = np.asarray(signal, float)
    lo, hi = np.percentile(s, 5), np.percentile(s, 95)
    if hi - lo < min_contrast:
        raise ValueError(f"brightness range {hi - lo:.1f} is below {min_contrast}: does the camera see the screen?")
    x = (s - lo) / (hi - lo)
    rising, falling, unseen = [], [], 0
    for i, (tf, lv) in enumerate(zip(flip_t, flip_level)):
        if i == 0 or flip_level[i - 1] == lv:
            continue
        t_next = flip_t[i + 1] if i + 1 < len(flip_t) else np.inf
        before = x[(t > tf - BEFORE_S) & (t <= tf)]
        after = x[(t > tf + SETTLED_S) & (t < t_next)]
        if not len(before) or not len(after):
            unseen += 1
            continue
        b, a = np.median(before), np.median(after)
        if (a - b if lv else b - a) < min_step:
            unseen += 1
            continue
        mid = (a + b) / 2
        sel = np.nonzero((t > tf) & (t < t_next) & ((x > mid) if lv else (x < mid)))[0]
        if len(sel):
            (rising if lv else falling).append(t[sel[0]] - tf)
    return {"rising": np.array(rising), "falling": np.array(falling), "lo": float(lo), "hi": float(hi),
            "unseen": unseen}


def summarize(edges, interval, display):
    """Report dict (ms) from edge_delays output, the frame interval (s) and the display delay estimate (s)."""
    d = np.concatenate([edges["rising"], edges["falling"]])
    if len(d) == 0:
        raise ValueError("no flip was matched with a frame")
    ms = lambda v: round(1000 * float(v), 1)
    part = lambda a: ({"n": int(len(a)), "median_ms": ms(np.median(a)), "min_ms": ms(a.min()),
                       "max_ms": ms(a.max())} if len(a) else {"n": 0})
    med = float(np.median(d))
    return {
        "n_edges": int(len(d)), "flips_not_seen": edges.get("unseen", 0),
        "delay_median_ms": ms(med), "delay_p10_ms": ms(np.percentile(d, 10)),
        "delay_p90_ms": ms(np.percentile(d, 90)), "delay_min_ms": ms(d.min()),
        "spread_p90_p10_ms": ms(np.percentile(d, 90) - np.percentile(d, 10)),
        "frame_interval_ms": ms(interval), "display_ms_assumed": ms(display),
        "latency_est_ms": ms(med - interval / 2 - display),          # glass-to-stamp L, from the median
        "latency_best_case_ms": ms(d.min() - display),               # ... from the fastest edge
        "rising": part(edges["rising"]), "falling": part(edges["falling"]),
        "levels": [round(edges["lo"], 1), round(edges["hi"], 1)],
    }


def analyze(run, display):
    run = Path(run)
    with open(run / "flips.csv") as f:
        rows = list(csv.DictReader(f))
    flip_t = np.array([float(r["t_after"]) for r in rows])
    flip_level = np.array([int(r["level"]) for r in rows])
    paint = np.array([float(r["t_after"]) - float(r["t_before"]) for r in rows])
    report = {"run": str(run), "flips": int(len(rows)),
              "flip_call_median_ms": round(1000 * float(np.median(paint)), 1), "cameras": {}}
    for tf in sorted(run.glob("*_t.npy")):
        name = tf.name[:-len("_t.npy")]
        t = np.load(tf)
        thumbs = np.load(run / f"{name}_thumbs.npy")
        if len(t) < 10:                              # a camera that stalled (camA, 2026-12-16 21:42)
            report["cameras"][name] = {"error": f"only {len(t)} frames: the camera stalled", "frames": int(len(t))}
            continue
        signal, n_px = signal_from_thumbs(thumbs)
        interval = float(np.median(np.diff(t)))
        try:
            rep = summarize(edge_delays(flip_t, flip_level, t, signal), interval, display)
        except ValueError as e:
            rep = {"error": str(e)}
        rep["frames"], rep["screen_px"] = int(len(t)), n_px
        report["cameras"][name] = rep
    return report


def print_report(rep):
    print(f"{rep['run']}: {rep['flips']} flips (flip call {rep['flip_call_median_ms']} ms)")
    for name, r in rep["cameras"].items():
        if "error" in r:
            print(f"  {name}: {r['error']}")
            continue
        print(f"  {name}: {r['n_edges']} edges ({r['flips_not_seen']} flips not seen)  "
              f"delay median {r['delay_median_ms']} ms  "
              f"p10-p90 {r['delay_p10_ms']}-{r['delay_p90_ms']} (spread {r['spread_p90_p10_ms']}, frame "
              f"{r['frame_interval_ms']})  min {r['delay_min_ms']}  rising {r['rising'].get('median_ms')} / "
              f"falling {r['falling'].get('median_ms')}")
        print(f"         glass-to-stamp latency ~{r['latency_est_ms']} ms (best case {r['latency_best_case_ms']}), "
              f"display delay assumed {r['display_ms_assumed']} ms")


def record(seconds, out, cam_kw=None):
    import cv2

    from bouncer.vision.camera import open_pair

    frames = {}

    def keeper(name):
        ts, ths = [], []
        frames[name] = (ts, ths)

        def on_frame(t, gray):
            ths.append(cv2.resize(gray, THUMB, interpolation=cv2.INTER_AREA))
            ts.append(t)       # after the thumbnail, so both lists are never one apart when read
        return on_frame

    cams = open_pair(**(cam_kw or {}))
    try:
        for c in cams:
            c.on_frame = keeper(c.name)
        win = "latency_check (q aborts)"
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
        cv2.setWindowProperty(win, cv2.WND_PROP_TOPMOST, 1)   # opened behind other windows on 2026-12-16
        black = np.zeros((90, 160), np.uint8)
        white = np.full_like(black, 255)
        cv2.imshow(win, black)
        t_settle = time.perf_counter() + 2.0         # the cameras' auto exposure settles on the black screen
        while time.perf_counter() < t_settle:
            cv2.waitKey(5)
        flips, level = [], 0
        t_end = time.perf_counter() + seconds
        t_next = time.perf_counter()
        while time.perf_counter() < t_end:
            if time.perf_counter() >= t_next:
                level ^= 1
                t0 = time.perf_counter()
                cv2.imshow(win, white if level else black)
                cv2.waitKey(1)                       # the window repaints here
                flips.append((t0, time.perf_counter(), level))
                t_next = flips[-1][1] + random.uniform(0.25, 0.45)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                print("aborted")
                return None
        time.sleep(0.5)                              # frames of the last flip arrive
    finally:
        cv2.destroyAllWindows()
        for c in cams:
            c.on_frame = None
            c.close()
    out.mkdir(parents=True)
    with open(out / "flips.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_before", "t_after", "level"])
        w.writerows(flips)
    for name, (ts, ths) in frames.items():
        n = min(len(ts), len(ths))
        np.save(out / f"{name}_t.npy", np.array(ts[:n]))
        np.save(out / f"{name}_thumbs.npy", np.array(ths[:n], np.uint8))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer latency-check", description=__doc__.split("\n")[0])
    ap.add_argument("--seconds", type=float, default=20.0, help="length of the flashing, s")
    ap.add_argument("--display-ms", type=float, default=0.0,
                    help="estimated display delay, subtracted from the latency (default 0: an upper bound)")
    ap.add_argument("--analyze", metavar="RUN", help="analyse a saved runs/<time>-latency folder instead")
    ap.add_argument("--label", default="latency")
    ap.add_argument("--width", type=int, help="capture width (default: the camera module's WIDTH)")
    ap.add_argument("--height", type=int, help="capture height (default: the camera module's HEIGHT)")
    ap.add_argument("--fps", type=int, help="requested frame rate (default: the camera module's FPS)")
    ap.add_argument("--exposure-ms", type=float, help="fixed exposure, ms (default: the camera module's EXPOSURE_MS)")
    a = ap.parse_args(argv)
    if a.analyze:
        run = Path(a.analyze)
    else:
        print("Point both cameras at this screen. Flashing starts in 2 s and runs "
              f"{a.seconds:.0f} s; q aborts.")
        cam_kw = {k: v for k, v in (("width", a.width), ("height", a.height), ("fps", a.fps),
                                    ("exposure_ms", a.exposure_ms)) if v}
        run = record(a.seconds, paths.RUNS / f"{time.strftime('%Y%m%d-%H%M%S')}-{a.label}", cam_kw)
        if run is None:
            return
    rep = analyze(run, a.display_ms / 1000)
    with open(run / "report.json", "w") as f:
        json.dump(rep, f, indent=2)
    print_report(rep)


if __name__ == "__main__":
    main()
