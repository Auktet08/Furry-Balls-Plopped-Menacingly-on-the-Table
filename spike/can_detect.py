"""Find a stationary upright cylinder (a can, a jar) with both cameras and send its 3D position to sim_pick.py.

    .venv/bin/python spike/can_detect.py --ref-distance 1.0  # object placed ~1.0 m away: measures the baseline
                                                             # and the object's size, prints them on quit
    .venv/bin/python spike/can_detect.py --baseline 0.30 --obj-height 0.15 --obj-diameter 0.085
                                                             # measured/known values (better)
    .venv/bin/python spike/can_detect.py                     # can defaults; baseline from the can's size

Three ways to get scale, in order of preference: a measured --baseline; --ref-distance, the object's distance
from the bar measured or guessed; or nothing, where the object's known --obj-height sets the scale.

How it finds the can: press b with the can out of view to store each camera's background. After that, the
largest region that differs from the background is the can. Auto exposure can't be turned off on macOS, so the
background is scaled to the current frame's brightness before comparing. Shadows count as "different", so
light the can from the cameras' side or from above to keep its shadow behind or under it.

3D position, with no calibration (plan step 3 does that): the same side-by-side pinhole model as stereo.py.

    depth Z = f * baseline / disparity,  disparity = u_left - u_right   (u = the blob's centre column)

The blob's centre lies on the can's front surface, so one can radius is added to Z to reach its axis. The
estimate is the median of the last 30 frames, since the can does not move.

Cross-checks on screen:
    "Z size"   depth from the object's height in the image (f * obj-height / height px). Agrees with Z only if the
               whole can is visible and its shadow is not part of the blob.
    "spread"   how much the last 30 estimates scatter, mm. Small means steady.

Keys: b background (can out of view), n clear, p pick (sim starts the grasp), r reset the sim, q quit.
Trackbars: cutoff (brightness difference that counts) and min area (px).
"""

import argparse
import collections
import json
import socket
import time

import cv2
import numpy as np

import _path  # noqa: F401  (the repository root on sys.path, for the bouncer package)
from bouncer.vision.camera import F_PX, HEIGHT, WIDTH, open_pair, stats_text

CAN_R, CAN_H = 0.033, 0.122  # 330 ml can, m
_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))


class CanDetector:
    """detect(gray) -> (dict or None, mask). One per camera, because each has its own background."""

    def __init__(self, settings):
        self.s = settings
        self.background = None

    def set_background(self, gray):
        self.background = None if gray is None else cv2.GaussianBlur(gray, (5, 5), 0).astype(np.float32)

    def detect(self, gray):
        if self.background is None or self.background.shape != gray.shape:
            return None, np.zeros_like(gray)
        img = cv2.GaussianBlur(gray, (5, 5), 0).astype(np.float32)
        # Match the background's overall brightness to this frame (auto exposure shifts it when the can enters).
        gain = (np.median(img[::8, ::8]) + 1.0) / (np.median(self.background[::8, ::8]) + 1.0)
        diff = np.clip(np.abs(img - self.background * gain), 0, 255).astype(np.uint8)
        _, mask = cv2.threshold(diff, self.s["cutoff"], 255, cv2.THRESH_BINARY)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _KERNEL)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _KERNEL, iterations=2)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None, mask
        c = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(c)
        if area < self.s["min_area"]:
            return None, mask
        mom = cv2.moments(c)
        x, y, w, h = cv2.boundingRect(c)
        return {"u": mom["m10"] / mom["m00"], "v": mom["m01"] / mom["m00"], "x": x, "y": y, "w": w, "h": h,
                "area": area}, mask


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--baseline", type=float, help="measured distance between lens centres, m")
    ap.add_argument("--ref-distance", type=float,
                    help="the object's distance from the bar, m (rough is fine). Sets the scale, and the "
                         "baseline and object size are measured from it and printed on quit")
    ap.add_argument("--obj-height", type=float, default=CAN_H, help="object height, m (default: 330 ml can)")
    ap.add_argument("--obj-diameter", type=float, default=2 * CAN_R, help="object diameter, m (default: can)")
    ap.add_argument("--cams", type=int, nargs=2, help="OpenCV indexes, left then right (default: auto)")
    ap.add_argument("--f-px", type=float, default=F_PX, help="focal length, px (default %(default).1f)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5006)
    args = ap.parse_args()
    if args.baseline and args.ref_distance:
        ap.error("give --baseline or --ref-distance, not both")
    mode = "baseline" if args.baseline else "ref" if args.ref_distance else "size"

    settings = {"cutoff": 30, "min_area": 1500}
    cam_l, cam_r = open_pair(args.cams)
    dets = {c.index: CanDetector(settings) for c in (cam_l, cam_r)}
    f, cx, cy = args.f_px, WIDTH / 2, HEIGHT / 2
    obj_r = args.obj_diameter / 2
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest = (args.host, args.port)

    win = "can_detect (b background, n clear, p pick, r reset, q quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.createTrackbar("cutoff", win, settings["cutoff"], 120, lambda x: settings.update(cutoff=max(1, x)))
    cv2.createTrackbar("min area", win, settings["min_area"], 20000,
                       lambda x: settings.update(min_area=max(100, x)))

    hist = collections.deque(maxlen=30)    # recent 3D estimates; the object does not move, so take the median
    scale = collections.deque(maxlen=90)   # recent (baseline, height, diameter) estimates in ref/size modes
    t_send, neg_disp, info = 0.0, 0, "press b with the object out of view"
    try:
        while True:
            frames, found = [], []
            for c in (cam_l, cam_r):
                _, _, gray, _ = c.latest()
                if gray is None:
                    gray = np.zeros((HEIGHT, WIDTH), np.uint8)
                res, mask = dets[c.index].detect(gray)
                frames.append((c, gray, mask, res))
                found.append(res)

            est = None
            if all(found):
                dl, dr = found
                disp = dl["u"] - dr["u"]
                h_px, w_px = (dl["h"] + dr["h"]) / 2, (dl["w"] + dr["w"]) / 2
                if disp > 2.0:
                    if mode == "ref" and len(scale) < scale.maxlen:
                        # Known distance to the axis -> front-surface depth -> baseline and object size.
                        # Only while the object sits at --ref-distance: after 90 frames (~3 s) the scale is
                        # locked, so moving the object afterwards moves Z instead of rescaling.
                        z_front = args.ref_distance - obj_r
                        scale.append((z_front * disp / f, h_px * z_front / f, w_px * z_front / f))
                    elif mode == "size":
                        z_front = f * args.obj_height / h_px
                        scale.append((z_front * disp / f, args.obj_height, w_px * z_front / f))
                    B = args.baseline if mode == "baseline" else float(np.median([s[0] for s in scale]))
                    Z = f * B / disp + obj_r
                    X = (dl["u"] - cx) * Z / f - B / 2
                    Y = ((dl["v"] + dr["v"]) / 2 - cy) * Z / f
                    hist.append((X, Y, Z))
                    est = np.median(np.array(hist), axis=0)
                    spread = np.std(np.array(hist), axis=0).max() * 1000
                    z_size = f * args.obj_height / h_px + obj_r
                    scale_txt = {"baseline": f"baseline {B:.3f} m",
                                 "ref": f"baseline {B:.3f} m (from ref, "
                                        + ("locked" if len(scale) == scale.maxlen
                                           else f"measuring {len(scale)}/{scale.maxlen}: keep it at "
                                                f"{args.ref_distance} m") + ")",
                                 "size": f"baseline {B:.3f} m (from obj height)"}[mode]
                    if mode != "baseline":
                        hh, dd = np.median([s[1] for s in scale]), np.median([s[2] for s in scale])
                        scale_txt += f"  object {hh * 100:.1f} cm tall, {dd * 100:.1f} cm wide"
                    info = (f"X {est[0]:+.3f}  Y {est[1]:+.3f}  Z {est[2]:.3f} m   Z size {z_size:.2f} m   "
                            f"disp {disp:.0f} px  dv {dl['v'] - dr['v']:+.0f} px  spread {spread:.0f} mm")
                    info2 = scale_txt
                else:
                    neg_disp += 1
                    info, info2 = f"disparity {disp:.0f} px: cameras swapped, or the two blobs differ", ""
            else:
                info2 = ""
                if any(d.background is not None for d in dets.values()):
                    hist.clear()
                    info = "object not found in " + " and ".join(
                        n for n, r in zip(("left", "right"), found) if r is None)

            now = time.perf_counter()
            if est is not None and now - t_send > 0.1:
                sock.sendto(json.dumps({"type": "can", "p": [float(v) for v in est]}).encode(), dest)
                t_send = now
            if neg_disp > 60:
                print(f"Disparity keeps coming out negative. If the object is in both views, the cameras are "
                      f"probably swapped: try --cams {cam_r.index} {cam_l.index}")
                neg_disp = 0

            rows = []
            for c, gray, mask, res in frames:
                img = cv2.cvtColor(cv2.resize(gray, None, fx=0.5, fy=0.5), cv2.COLOR_GRAY2BGR)
                msk = cv2.cvtColor(cv2.resize(mask, None, fx=0.5, fy=0.5), cv2.COLOR_GRAY2BGR)
                if res:
                    for v in (img, msk):
                        cv2.rectangle(v, (res["x"] // 2, res["y"] // 2),
                                      ((res["x"] + res["w"]) // 2, (res["y"] + res["h"]) // 2), (0, 0, 255), 2)
                        cv2.drawMarker(v, (int(res["u"] / 2), int(res["v"] / 2)), (0, 255, 255),
                                       cv2.MARKER_CROSS, 14, 2)
                bg = "  bg" if dets[c.index].background is not None else "  no bg"
                cv2.putText(img, stats_text(c) + bg, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                rows.append(np.hstack([img, msk]))
            view = np.vstack(rows)
            cv2.putText(view, info, (10, view.shape[0] - 45), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.putText(view, info2, (10, view.shape[0] - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imshow(win, view)

            key = cv2.waitKey(30) & 0xFF
            if key == ord("b"):
                for c in (cam_l, cam_r):
                    dets[c.index].set_background(c.latest()[2])
                hist.clear()
                scale.clear()
                info = "background stored: put the object in view"
            elif key == ord("n"):
                for d in dets.values():
                    d.set_background(None)
                hist.clear()
                scale.clear()
            elif key == ord("p"):
                sock.sendto(json.dumps({"type": "pick"}).encode(), dest)
            elif key == ord("r"):
                sock.sendto(json.dumps({"type": "reset"}).encode(), dest)
            elif key == ord("q"):
                break
    finally:
        cam_l.close()
        cam_r.close()
        cv2.destroyAllWindows()
        if scale and mode != "baseline":
            b, h, d = (float(np.median([s[i] for s in scale])) for i in range(3))
            print(f"measured ({mode} mode): baseline {b:.3f} m, object {h:.3f} m tall, {d:.3f} m wide")
            print(f"next time: --baseline {b:.3f} --obj-height {h:.3f} --obj-diameter {d:.3f}")
            print(f"sim:       --obj-height {h:.3f} --obj-diameter {d:.3f}")


if __name__ == "__main__":
    main()
