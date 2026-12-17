"""The live tracker's window: both cameras with their detections, the latest 3D point, the camB delay, the latest
bounce, and the keys. It reads only snapshots (the pipeline's and each camera's newest frame), so however long it
takes to draw, no point waits for it.

Keys:  b background (ball out of view first)   n forget it   SPACE start/stop a take   q quit
       r re-measure the camB delay (also the "redo calibration" button)
"""

import time

import cv2
import numpy as np

from bouncer.vision.camera import stats_text
from bouncer.vision.detector import draw

TITLE = "track3d (b bg, n clear, r redo calibration, SPACE take, q quit)"
VIEW_W = 640                                   # px per camera view; the window is two views side by side
BUTTON = (1040, 8, 1272, 44)                   # "redo calibration", window px (x0, y0, x1, y1)


def status_lines(snap, now, fps_a):
    """(point line, rates line, bounce line) from a pipeline snapshot."""
    recent = snap["recent"]
    fresh = [q for q in recent if now - q["t"] < 1.0]
    lock = len(fresh) / (fps_a or 120.0)       # share of the last second's camA frames with a 3D point
    if recent and now - recent[-1]["t"] < 0.1:
        q = recent[-1]
        p = q["p"] * 1000
        vtxt = "" if q["v"] is None else "   v %5.2f %5.2f %5.2f m/s" % tuple(q["v"])
        text = f"x {p[0]:6.0f} y {p[1]:6.0f} z {p[2]:6.0f} mm{vtxt}   reproj {q['reproj']:.2f}px"
    else:
        text = "no 3D ball"
    age = "" if snap["age_ms_p50"] is None else f"   age {snap['age_ms_p50']:.1f} ms"
    text2 = (f"lock {lock * 100:3.0f}%   tracker {snap['cost_ms']:.2f} ms/frame{age}"
             + (f"   camB delay {snap['b_delay'] * 1000:+.2f} ms" if snap["locked"] else "")
             + ("" if snap["take_points"] is None else f"   REC {snap['take_points']}"))
    text3 = ""
    imp, apex = snap["last_events"].get("impact"), snap["last_events"].get("apex")    # the bounce task's events
    if imp is not None and now - imp["t"] < 2.0:
        per = "-" if imp["period"] is None else f"{imp['period'] * 1000:.0f} ms"
        dr = "-" if imp["dxy"] is None else "%+.0f %+.0f mm" % tuple(1000 * np.array(imp["dxy"]))
        text3 = f"bounce: period {per}   drift {dr}"
        if apex is not None and apex["t"] > imp["t"] and apex["h"] is not None:
            text3 += f"   apex {apex['h'] * 1000:.0f} mm above impact"
    return text, text2, text3


def render(live, snap, frames, now):
    """The window's image: camA | camB, each scaled to VIEW_W wide, with the status lines on top."""
    views = []
    for c, f in zip(live.cams, frames):
        s = VIEW_W / f[2].shape[1]
        vis = cv2.cvtColor(cv2.resize(f[2], None, fx=s, fy=s), cv2.COLOR_GRAY2BGR)
        draw(vis, f[3][0], s)
        has_bg = getattr(live.dets[c.index], "background", None) is not None
        cv2.putText(vis, stats_text(c) + ("  bg" if has_bg else ""),
                    (10, vis.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
        views.append(vis)
    vis = np.hstack(views)
    text, text2, text3 = status_lines(snap, now, live.cams[0].stats()["fps"])
    cv2.putText(vis, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    cv2.putText(vis, text2, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (0, 0, 255) if snap["take_points"] is not None else (0, 255, 255), 2)
    if text3:
        cv2.putText(vis, text3, (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
    if not snap["locked"]:
        cv2.putText(vis, snap["lock_status"], (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 128, 255), 2)
    cv2.rectangle(vis, BUTTON[:2], BUTTON[2:], (40, 40, 160), -1)
    cv2.rectangle(vis, BUTTON[:2], BUTTON[2:], (255, 255, 255), 1)
    cv2.putText(vis, "redo calibration (r)", (BUTTON[0] + 12, BUTTON[1] + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (255, 255, 255), 2)
    return vis


def run_window(live, seconds=None):
    """Show the window until q (or `seconds`). live: a LiveTracker (bouncer/vision/live.py)."""
    ui = {"redo": False}

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and BUTTON[0] <= x <= BUTTON[2] and BUTTON[1] <= y <= BUTTON[3]:
            ui["redo"] = True

    cv2.namedWindow(TITLE)
    cv2.setMouseCallback(TITLE, on_mouse)
    t_end = None if seconds is None else time.perf_counter() + seconds
    try:
        while t_end is None or time.perf_counter() < t_end:
            live.check()
            frames = [c.latest() for c in live.cams]
            if any(f[2] is None or f[3] is None for f in frames):
                time.sleep(0.01)
                continue
            cv2.imshow(TITLE, render(live, live.pipeline.snapshot(), frames, time.perf_counter()))
            key = cv2.waitKey(5) & 0xFF
            if key == ord("b"):
                live.set_background()
            elif key == ord("n"):
                live.clear_background()
            elif key == ord("r") or ui["redo"]:
                ui["redo"] = False
                live.pipeline.redo_delay()
            elif key == ord(" "):
                live.toggle_take()
            elif key == ord("q"):
                break
    finally:
        cv2.destroyAllWindows()
