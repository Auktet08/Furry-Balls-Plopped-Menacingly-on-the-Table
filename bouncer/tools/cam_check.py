"""Show both Arducams side by side with live frame-rate stats.

    python -m bouncer cam-check               # window; q to quit
    python -m bouncer cam-check --headless 10 # no window, print stats for 10 s

The left image is camA and the right image camB (CAM_KEYS in bouncer/vision/camera.py); both are turned upright
(ROTATE_180).
Seen from behind the bar camA is the right camera, so the panels are in the order you see when facing the cameras.
To override the order, pass --cams with OpenCV indexes, left then right.
"""

import argparse
import time

import cv2
import numpy as np

from bouncer.vision.camera import FPS, HEIGHT, WIDTH, open_pair, stats_text


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer cam-check", description=__doc__.split("\n\n")[0])
    ap.add_argument("--cams", type=int, nargs=2, help="OpenCV indexes, left then right (default: auto)")
    ap.add_argument("--width", type=int, default=WIDTH)
    ap.add_argument("--height", type=int, default=HEIGHT)
    ap.add_argument("--fps", type=int, default=FPS)
    ap.add_argument("--headless", type=float, metavar="SECONDS", help="print stats instead of showing a window")
    args = ap.parse_args(argv)

    cams = open_pair(args.cams, width=args.width, height=args.height, fps=args.fps)
    print("opened cameras", [c.index for c in cams])
    try:
        if args.headless:
            t_end = time.perf_counter() + args.headless
            while time.perf_counter() < t_end:
                time.sleep(1.0)
                print(" | ".join(stats_text(c) for c in cams))
            return
        best = {}  # highest focus score seen per camera, for turning the lens to its peak
        while True:
            views = []
            for c in cams:
                _, _, gray, _ = c.latest()
                if gray is None:
                    gray = np.zeros((args.height, args.width), np.uint8)
                # macOS may deliver a different size than requested (e.g. 1280x720), so scale every view to
                # one display size and print the real frame size on it.
                # Focus score: variance of the Laplacian over the centre half of the image. Higher is sharper;
                # turn the M12 lens until it peaks. Only compare scores while both cameras see the same scene.
                h, w = gray.shape
                focus = cv2.Laplacian(gray[h // 4 : 3 * h // 4, w // 4 : 3 * w // 4], cv2.CV_64F).var()
                best[c.index] = max(best.get(c.index, 0.0), focus)
                size_txt = f"{w}x{h}  focus {focus:.0f}  best {best[c.index]:.0f}  (r resets)"
                v = cv2.cvtColor(cv2.resize(gray, (args.width // 2, args.height // 2)), cv2.COLOR_GRAY2BGR)
                cv2.putText(v, stats_text(c), (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                cv2.putText(v, size_txt, (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                views.append(v)
            cv2.imshow("cam_check (q to quit)", np.hstack(views))
            key = cv2.waitKey(15) & 0xFF
            if key == ord("q"):
                break
            if key == ord("r"):
                best.clear()
    finally:
        for c in cams:
            c.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
