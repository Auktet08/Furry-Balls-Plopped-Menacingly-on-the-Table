"""Replay a clip from ball_clip.py and tune the detector on it, frame by frame.

    .venv/bin/python spike/replay.py runs/<time>-clip-hand1      # default: the newest clip

Both cameras side by side. Red = pixels counted as foreground (the mask), green circle = the blob picked as
the ball, "--" = no ball accepted. The detector re-runs on every frame with the slider settings.

Sliders: frame, cutoff, min_r, max_r (px at full resolution), min_circ (x100).
Keys:
    space   play / pause (plays at 1/4 speed)
    , .     step one frame back / forward (pauses)
    m       jump to the next frame where either camera finds no ball
    s       save the slider settings to config/detect_params.json (used by the tracker, ball_bounce.py and stereo.py)
    q       quit without saving

Frames are stored at half resolution; they are upscaled before detection so the radius limits stay in
full-resolution pixels, as in the live tools. Masks look slightly softer than live.
"""

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

from ball_bounce import RUNS
import _path  # noqa: F401  (the repository root on sys.path, for the bouncer package)
from bouncer.vision.detector import BallDetector, DetectParams, draw

HALF = 0.5


def load(clip):
    cams = []
    for nm in ("left", "right"):
        f = clip / f"{nm}_frames.npz"
        if not f.exists():
            continue
        z = np.load(f)
        bg = z["background"]
        cams.append({"name": nm, "t": z["t"], "gray": z["gray"],
                     "bg": cv2.resize(bg, None, fx=1 / HALF, fy=1 / HALF) if bg.size else None})
    return cams


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("clip", nargs="?", help="a runs/*-clip-* folder (default: the newest with raw frames)")
    args = ap.parse_args()
    if args.clip:
        clip = Path(args.clip)
    else:
        found = sorted(p.parent for p in RUNS.glob("*-clip-*/left_frames.npz"))
        if not found:
            sys.exit("No clip with raw frames yet. Record one with spike/ball_clip.py.")
        clip = found[-1]
    cams = load(clip)
    if not cams:
        sys.exit(f"{clip} has no *_frames.npz (clips recorded before raw frames were kept can't be re-tuned).")
    print("replaying", clip)

    p = DetectParams.load()
    det = BallDetector(p)
    # The camera with the most frames sets the timeline; the other shows its frame nearest in time.
    master = max(cams, key=lambda c: len(c["t"]))["t"]
    n = len(master)
    t0 = min(c["t"][0] for c in cams)

    def at(c, i):
        return int(np.argmin(np.abs(c["t"] - master[i])))

    win = f"replay {clip.name}  (space play, , . step, m next miss, s save, q quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.createTrackbar("frame", win, 0, n - 1, lambda x: None)
    cv2.createTrackbar("cutoff", win, p.thresh, 255, lambda x: None)
    cv2.createTrackbar("min_r", win, p.min_r, 150, lambda x: None)
    cv2.createTrackbar("max_r", win, p.max_r, 300, lambda x: None)
    cv2.createTrackbar("min_circ x100", win, int(round(p.min_circ * 100)), 100, lambda x: None)

    def detect(c, i):
        det.background = c["bg"] if c["bg"] is not None else None
        gray = cv2.resize(c["gray"][i], None, fx=1 / HALF, fy=1 / HALF)
        return det(gray)

    playing = False
    while True:
        i = cv2.getTrackbarPos("frame", win)
        p.thresh = cv2.getTrackbarPos("cutoff", win)
        p.min_r = max(1, cv2.getTrackbarPos("min_r", win))
        p.max_r = max(p.min_r + 1, cv2.getTrackbarPos("max_r", win))
        p.min_circ = cv2.getTrackbarPos("min_circ x100", win) / 100

        views, found = [], []
        for c in cams:
            j = at(c, i)
            d, mask = detect(c, j)
            found.append(d is not None)
            img = cv2.cvtColor(c["gray"][j], cv2.COLOR_GRAY2BGR)
            red = img.copy()
            red[cv2.resize(mask, None, fx=HALF, fy=HALF, interpolation=cv2.INTER_NEAREST) > 0] = (0, 0, 255)
            img = cv2.addWeighted(img, 0.55, red, 0.45, 0)
            draw(img, d, HALF, color=(0, 255, 0))
            lab = f"{c['name']}  {c['t'][j] - t0:6.3f} s  frame {j}  " + (f"r {d.r:.0f} px  circ {d.circ:.2f}" if d else "--  no ball")
            cv2.putText(img, lab, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            views.append(img)
        status = np.zeros((30, sum(v.shape[1] for v in views), 3), np.uint8)
        cv2.putText(status, f"cutoff {p.thresh}  radius {p.min_r}-{p.max_r} px  min roundness {p.min_circ:.2f}"
                    + ("   PLAYING" if playing else "   paused"), (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 255), 1)
        cv2.imshow(win, np.vstack([np.hstack(views), status]))

        key = cv2.waitKey(33 if playing else 30) & 0xFF
        if playing:
            cv2.setTrackbarPos("frame", win, (i + 1) % n)
        if key == ord(" "):
            playing = not playing
        elif key in (ord(","), ord(".")):
            playing = False
            cv2.setTrackbarPos("frame", win, int(np.clip(i + (1 if key == ord(".") else -1), 0, n - 1)))
        elif key == ord("m"):
            playing = False
            for k in range(i + 1, n):
                if not all(detect(c, at(c, k))[0] is not None for c in cams):
                    cv2.setTrackbarPos("frame", win, k)
                    break
        elif key == ord("s"):
            p.save()
            print("saved", vars(p))
        elif key == ord("q"):
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
