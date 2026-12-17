"""Tune the ball detector on both cameras: live image and mask side by side, sliders for the settings.

    python -m bouncer detect-tune [--cams A B]

Keys in the window:
    b   capture the background (move the ball out of view first). After that, only things brighter than the
        background count, which removes lamps, screens and windows. Lower the cutoff to ~30-60 when using it.
    n   forget the background
    s   save the settings to config/detect_params.json (the tracker loads them)
    q   save and quit
"""

import argparse
from dataclasses import asdict

import cv2
import numpy as np

from bouncer.vision.camera import open_pair, stats_text
from bouncer.vision.detector import PARAMS_FILE, BallDetector, DetectParams, draw


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer detect-tune", description=__doc__.split("\n\n")[0])
    ap.add_argument("--cams", type=int, nargs=2, help="OpenCV indexes, left then right (default: auto)")
    args = ap.parse_args(argv)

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
                info = ("no ball" if det is None
                        else f"u {det.u:6.1f}  v {det.v:6.1f}  r {det.r:4.1f}  round {det.circ:.2f}")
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
