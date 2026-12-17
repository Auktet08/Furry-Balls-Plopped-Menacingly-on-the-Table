"""Find a white ping-pong ball by brightness; and what any detector promises the cameras and the tracker (Detector).

The cameras are monochrome, so the detector keeps pixels brighter than a cutoff, cleans up specks, and picks
the roundest blob of a plausible size. Its centre comes from the blob's image moments, which gives sub-pixel
precision. With a background frame set (key b in the tracker's window), only pixels brighter than the background
count, which removes lamps, screens and windows.

The settings are tuned on both cameras with `bouncer detect-tune` and kept in config/detect_params.json.
"""

import json
import math
from dataclasses import asdict, dataclass
from typing import Protocol, runtime_checkable

import cv2

from bouncer import paths

PARAMS_FILE = paths.CONFIG / "detect_params.json"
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


@runtime_checkable
class Detector(Protocol):
    """What a camera's reader thread runs on every frame (bouncer/vision/camera.py `process`): a grey image in, (a
    detection or None, a mask for the window) out. A detection is anything with u and v, its image point in px
    (Detection below); the tracker reads only those. One detector per camera, made by the caller
    (bouncer/vision/live.py LiveTracker's detector_factory). set_background(gray) gives it a frame of what to ignore,
    set_background(None) makes it forget it; a detector with no use for one may do nothing."""

    def __call__(self, gray): ...

    def set_background(self, gray): ...


@dataclass
class Detection:
    u: float      # ball centre, px from the left
    v: float      # ball centre, px from the top
    r: float      # radius, px
    circ: float   # roundness, 0-1


class BallDetector:
    """A Detector: callable(gray) -> (Detection or None, mask). One per camera, because each has its own
    background."""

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
