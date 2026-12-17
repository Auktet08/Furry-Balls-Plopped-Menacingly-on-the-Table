"""Rough 3D ball position from both cameras, sent to the MuJoCo sim over UDP.

    .venv/bin/python spike/stereo.py --baseline 0.15        # distance between the two lens centres, metres

No calibration yet (that is plan step 3). It assumes the two cameras sit side by side, level, pointing the same
way, and uses the pinhole focal length from CAMERAS.md: 2.8 mm / 3 um = ~933 px at 1280x800.

    depth Z = f * baseline / disparity,  disparity = u_left - u_right

Expect left-right and height to be close and depth to be off by several cm: a 1 degree angle between the taped
cameras moves depth ~10 cm at 1 m. Two cross-checks on screen help:
    "Z size"    depth from the ball's size in the image (f * 0.02 m / radius). Should roughly agree with Z.
    "dv"        vertical mismatch between the two images, px. Near 0 when the cameras are level with each other.

The two cameras free-run, so their frames are not taken at the same instant. Each left detection is paired with
the right camera's position interpolated to the left frame's timestamp (plan R4: fuse by timestamp).

Camera frame used here: X right, Y down, Z forward (away from the cameras), origin midway between the lenses.

Keys: b capture background, n clear it, d drop a sim ball at the tracked position, q quit.
"""

import argparse
import csv
import json
import socket
import time

import cv2
import numpy as np

import _path  # noqa: F401  (the repository root on sys.path, for the bouncer package)
from bouncer.vision.camera import F_PX, HEIGHT, WIDTH, open_pair, stats_text
from bouncer.vision.detector import BallDetector, DetectParams, draw

BALL_R = 0.020             # m


def interp_at(samples, t):
    """Linearly interpolate (u, v) from a camera's detections at time t. samples: [(seq, t, det)], oldest first.

    Returns None if t is not bracketed by two detections less than 30 ms apart (a missed frame or two is fine,
    a long gap is not)."""
    for (_, t0, d0), (_, t1, d1) in zip(samples, samples[1:]):
        if t0 <= t <= t1:
            if d0 is None or d1 is None or t1 - t0 > 0.030:
                return None
            a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
            return d0.u + a * (d1.u - d0.u), d0.v + a * (d1.v - d0.v)
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--baseline", type=float, required=True, help="distance between lens centres, m")
    ap.add_argument("--cams", type=int, nargs=2, help="OpenCV indexes, left then right (default: auto)")
    ap.add_argument("--f-px", type=float, default=F_PX, help="focal length, px (default %(default).1f)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--log", help="write every 3D point to this CSV file")
    args = ap.parse_args()

    params = DetectParams.load()
    print("detector settings:", params)
    detectors = {}

    def factory(i):
        detectors[i] = BallDetector(params)
        return lambda gray: detectors[i](gray)[0]  # keep only the Detection, not the mask

    cam_l, cam_r = open_pair(args.cams, process_factory=factory)
    f, cx, cy, B = args.f_px, WIDTH / 2, HEIGHT / 2, args.baseline
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest = (args.host, args.port)
    log = csv.writer(open(args.log, "w", newline="")) if args.log else None
    if log:
        log.writerow(["t", "uL", "vL", "uR", "vR", "X", "Y", "Z", "Z_size"])

    last_l, last_point, last_info = 0, None, ""
    n_points, n_rate, t_rate, rate = 0, 0, time.perf_counter(), 0.0
    neg_disp = 0
    win = "stereo (b background, n clear, d drop sim ball, q quit)"
    t_show = 0.0
    try:
        while True:
            # Pair every new left detection with the right camera interpolated to the same instant.
            new_l = cam_l.history_since(last_l)
            r_hist = cam_r.history_since(0)
            for seq, t_l, det_l in new_l:
                if r_hist and r_hist[-1][1] < t_l:
                    break  # right camera has no frame after this one yet; try again next loop
                last_l = seq
                if det_l is None:
                    continue
                uv_r = interp_at(r_hist, t_l)
                if uv_r is None:
                    continue
                u_r, v_r = uv_r
                disp = det_l.u - u_r
                if disp <= 1.0:
                    neg_disp += 1
                    continue
                Z = f * B / disp
                X = (det_l.u - cx) * Z / f - B / 2
                Y = ((det_l.v + v_r) / 2 - cy) * Z / f
                z_size = f * BALL_R / det_l.r
                last_point = (X, Y, Z)
                last_info = f"Z size {z_size:5.2f} m   dv {det_l.v - v_r:+5.1f} px   disparity {disp:6.1f} px"
                sock.sendto(json.dumps({"type": "ball", "t": t_l, "p": [X, Y, Z]}).encode(), dest)
                n_points += 1
                n_rate += 1
                if log:
                    log.writerow([f"{t_l:.6f}", f"{det_l.u:.2f}", f"{det_l.v:.2f}", f"{u_r:.2f}", f"{v_r:.2f}",
                                  f"{X:.4f}", f"{Y:.4f}", f"{Z:.4f}", f"{z_size:.4f}"])

            now = time.perf_counter()
            if now - t_rate >= 1.0:
                rate, n_rate, t_rate = n_rate / (now - t_rate), 0, now
                if neg_disp > 20:
                    print("Disparity keeps coming out negative: the cameras are probably swapped. "
                          f"Try --cams {cam_r.index} {cam_l.index}")
                neg_disp = 0

            if now - t_show >= 1 / 30:  # redraw at 30 Hz; tracking above runs every loop
                t_show = now
                views = []
                for c in (cam_l, cam_r):
                    _, _, gray, det = c.latest()
                    if gray is None:
                        gray = np.zeros((HEIGHT, WIDTH), np.uint8)
                    v = cv2.cvtColor(cv2.resize(gray, None, fx=0.5, fy=0.5), cv2.COLOR_GRAY2BGR)
                    draw(v, det, 0.5)
                    bg = "  bg" if detectors[c.index].background is not None else ""
                    cv2.putText(v, stats_text(c) + bg, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                    views.append(v)
                img = np.hstack(views)
                if last_point:
                    X, Y, Z = last_point
                    txt = f"X {X:+.3f}  Y {Y:+.3f}  Z {Z:.3f} m   {rate:5.1f} pts/s"
                    cv2.putText(img, txt, (10, img.shape[0] - 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
                    cv2.putText(img, last_info, (10, img.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                                (0, 255, 255), 2)
                cv2.imshow(win, img)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("b"):
                for c in (cam_l, cam_r):
                    detectors[c.index].set_background(c.latest()[2])
            elif key == ord("n"):
                for d in detectors.values():
                    d.set_background(None)
            elif key == ord("d"):
                sock.sendto(json.dumps({"type": "drop"}).encode(), dest)
            elif key == ord("q"):
                break
    finally:
        print(f"sent {n_points} 3D points")
        cam_l.close()
        cam_r.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
