"""Find a white ping-pong ball by brightness, and a window to tune the detector on both cameras.

    .venv/bin/python spike/detect.py

The cameras are monochrome, so the detector keeps pixels brighter than a cutoff, cleans up specks, and picks
the roundest blob of a plausible size. Its centre comes from the blob's image moments, which gives sub-pixel
precision.

Keys in the window:
    b   capture the background (move the ball out of view first). After that, only things brighter than the
        background count, which removes lamps, screens and windows. Lower the cutoff to ~30-60 when using it.
    n   forget the background
    s   save the settings to spike/detect_params.json (stereo.py loads them)
    q   save and quit
"""

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import cv2
import numpy as np

PARAMS_FILE = Path(__file__).with_name("detect_params.json")
_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))


@dataclass
class DetectParams:
    thresh: int = 180       # brightness cutoff, 0-255
    min_r: int = 5          # smallest ball radius to accept, px
    max_r: int = 60         # largest, px. A 40 mm ball at 1 m is ~19 px radius at 1280x800, ~14 at 800x600
    min_circ: float = 0.55  # blob area / enclosing-circle area; 1.0 is a perfect disc

    @classmethod
    def load(cls):
        if PARAMS_FILE.exists():
            return cls(**json.loads(PARAMS_FILE.read_text()))
        return cls()

    def save(self):
        PARAMS_FILE.write_text(json.dumps(asdict(self), indent=2) + "\n")


@dataclass
class Detection:
    u: float      # ball centre, px from the left
    v: float      # ball centre, px from the top
    r: float      # radius, px
    circ: float   # roundness, 0-1


class BallDetector:
    """Callable(gray) -> (Detection or None, mask). One per camera, because each has its own background."""

    def __init__(self, params):
        self.p = params
        self.background = None

    def set_background(self, gray):
        self.background = cv2.GaussianBlur(gray, (5, 5), 0) if gray is not None else None

    def __call__(self, gray):
        p = self.p
        img = gray
        if self.background is not None and self.background.shape == gray.shape:
            # Saturating subtract: only pixels brighter than the stored background survive.
            img = cv2.subtract(cv2.GaussianBlur(gray, (5, 5), 0), self.background)
        _, mask = cv2.threshold(img, p.thresh, 255, cv2.THRESH_BINARY)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _KERNEL)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best, best_score = None, 0.0
        a_min, a_max = math.pi * p.min_r**2 * 0.5, math.pi * p.max_r**2
        for c in contours:
            area = cv2.contourArea(c)
            if not a_min <= area <= a_max:
                continue
            (_, _), r = cv2.minEnclosingCircle(c)
            circ = area / (math.pi * r * r + 1e-9)
            if circ < p.min_circ or not p.min_r <= r <= p.max_r:
                continue
            score = area * circ  # prefer big, round blobs
            if score > best_score:
                m = cv2.moments(c)
                best = Detection(m["m10"] / m["m00"], m["m01"] / m["m00"], r, circ)
                best_score = score
        return best, mask


def draw(view_bgr, det, scale=1.0, color=(0, 0, 255)):
    if det is None:
        return
    c = (int(det.u * scale), int(det.v * scale))
    cv2.circle(view_bgr, c, max(2, int(det.r * scale)), color, 2)
    cv2.drawMarker(view_bgr, c, color, cv2.MARKER_CROSS, 10, 1)


def main():
    from cams import open_pair, stats_text  # imported here so stereo.py can import this file cheaply

    ap = argparse.ArgumentParser()
    ap.add_argument("--cams", type=int, nargs=2, help="OpenCV indexes, left then right (default: auto)")
    args = ap.parse_args()

    params = DetectParams.load()
    detectors = {}

    def factory(i):
        detectors[i] = BallDetector(params)
        return detectors[i]

    cams = open_pair(args.cams, process_factory=factory, history_len=1)
    win = "detect (b background, n clear, s save, q quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.createTrackbar("cutoff", win, params.thresh, 255, lambda x: setattr(params, "thresh", x))
    cv2.createTrackbar("min r px", win, params.min_r, 100, lambda x: setattr(params, "min_r", max(1, x)))
    cv2.createTrackbar("max r px", win, params.max_r, 200, lambda x: setattr(params, "max_r", max(2, x)))
    cv2.createTrackbar("roundness %", win, int(params.min_circ * 100), 100,
                       lambda x: setattr(params, "min_circ", x / 100))
    try:
        while True:
            rows = []
            for c in cams:
                _, _, gray, result = c.latest()
                if gray is None or result is None:
                    continue
                det, mask = result
                img = cv2.cvtColor(cv2.resize(gray, None, fx=0.5, fy=0.5), cv2.COLOR_GRAY2BGR)
                msk = cv2.cvtColor(cv2.resize(mask, None, fx=0.5, fy=0.5), cv2.COLOR_GRAY2BGR)
                draw(img, det, 0.5)
                draw(msk, det, 0.5)
                label = stats_text(c) + ("  bg" if detectors[c.index].background is not None else "")
                cv2.putText(img, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                info = "no ball" if det is None else f"u {det.u:6.1f}  v {det.v:6.1f}  r {det.r:4.1f}  round {det.circ:.2f}"
                cv2.putText(msk, info, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
                rows.append(np.hstack([img, msk]))
            if len(rows) == 2:
                cv2.imshow(win, np.vstack(rows))
            key = cv2.waitKey(15) & 0xFF
            if key == ord("b"):
                for c in cams:
                    detectors[c.index].set_background(c.latest()[2])
            elif key == ord("n"):
                for d in detectors.values():
                    d.set_background(None)
            elif key == ord("s"):
                params.save()
                print("saved", PARAMS_FILE, asdict(params))
            elif key == ord("q"):
                params.save()
                print("saved", PARAMS_FILE, asdict(params))
                break
    finally:
        for c in cams:
            c.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
