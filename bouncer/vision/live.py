"""The live 3D ball tracker with its window: both cameras -> ball position and velocity in the desk frame.

    python -m bouncer track                          # live, both cameras
    python -m bouncer track --label toss             # name for saved takes
    python -m bouncer track --video                  # also save both cameras' frames with each take
    python -m bouncer track --replay runs/<take> [--swap]    # offline, a saved take

Runs in the camera venv (.venv-calib: OpenCV 4 and aniposelib). `bouncer send live` runs the same tracker and sends
its points to the control process.

Keys (live):  b background (ball out of view first)   n forget it   SPACE start/stop a take   q quit
              r re-measure the camB delay (after the lock)

After each launch, toss the ball through both views a few times (calibration tosses): the tracker measures the
timing offset between the cameras from them and locks it (orange line until then, "camB delay" on the status line
after). Takes recorded before the lock use 0 ms and say "not locked" in report.json.

The method is in bouncer/vision/stereo.py, per-bounce events (plan R9) in bouncer/vision/events.py (the latest
bounce is shown on the status line), and what a take saves in bouncer/vision/takes.py.
"""

import argparse
import collections
import os
import time

import cv2
import numpy as np

from bouncer import paths
from bouncer.vision.camera import open_pair, stats_text
from bouncer.vision.detector import BallDetector, DetectParams, draw
from bouncer.vision.events import BounceEvents
from bouncer.vision.stereo import (CAMB_DELAY, DelayLock, Tracker3D, calibration_size_mismatch, latest_session,
                                   load_calib)
from bouncer.vision.takes import VideoRecorder, replay, save_take


def live(session, label, thresh, b_delay=None, aliases=True, video=None, on_point=None):
    """The live tracker with its window. on_point(t, p): called with every accepted point (desk frame, m) as soon
    as the tracker makes it, before the window does anything with it (the vision sender sends it from there)."""
    cg, R, t = load_calib(session)
    params = DetectParams.load()
    if thresh is not None:
        params.thresh = thresh
    dets = {}

    def factory(i):
        dets[i] = BallDetector(params)
        return dets[i]

    cams = open_pair(process_factory=factory, history_len=256)
    mismatch = calibration_size_mismatch(cg, [c.mode for c in cams])
    if mismatch:
        for c in cams:
            c.close()
        raise SystemExit(f"calibration {session} is for another capture mode: {mismatch}. Calibrate this mode "
                         "(docs/plans/anipose-setup.md) or choose another session with --session.")
    recs = []
    if video:
        recs = [VideoRecorder(c.name, video) for c in cams]
        for c, r in zip(cams, recs):
            c.on_frame = r.on_frame
        print(f"video: on, saved with each take at scale {video}")
    lock_info = None
    lock_d = DelayLock(cg) if b_delay is None else None
    if b_delay is None:
        b_delay = CAMB_DELAY
        print("camB delay: not locked yet; toss the ball through both views a few times")
    else:
        print(f"camB delay fixed at {b_delay*1000:+.2f} ms (--b-delay-ms)")
    trk = Tracker3D(cg, R, t, b_delay, aliases)
    bounce = BounceEvents()
    last_imp, last_apex = None, None
    last_check = 0.0
    last_seq = [0, 0]
    recent = collections.deque(maxlen=240)          # 3D points for the status line and lock rate (~2 s)
    take, take_pts, take_raw, take_dir, take_ev = False, [], None, None, []
    cost = collections.deque(maxlen=240)
    win = "track3d (b bg, n clear, r redo calibration, SPACE take, q quit)"
    cv2.namedWindow(win)
    BTN = (1040, 8, 1272, 44)                     # "redo calibration" button, window pixels (x0, y0, x1, y1)
    ui = {"redo": False}

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and BTN[0] <= x <= BTN[2] and BTN[1] <= y <= BTN[3]:
            ui["redo"] = True

    cv2.setMouseCallback(win, on_mouse)
    try:
        while True:
            # merge both cameras' new frames in timestamp order, then feed the tracker
            ev = []
            for k, c in enumerate(cams):
                for seq, tf, res in c.history_since(last_seq[k]):
                    last_seq[k] = seq
                    det = res[0] if res else None
                    ev.append((tf, k, det))
            ev.sort(key=lambda e: e[0])
            t0 = time.perf_counter()
            for tf, k, det in ev:
                if lock_d is not None:
                    lock_d.add(k, tf, None if det is None else (det.u, det.v))
                new = trk.add(k, tf, None if det is None else (det.u, det.v))
                if on_point is not None:
                    for q in new:
                        if q["ok"]:
                            on_point(q["t"], q["p"])
                recent.extend(q for q in new if q["ok"])
                evs = [e for q in new if q["ok"] for e in bounce.add(q["t"], q["p"])]
                for e in evs:
                    if e["type"] == "impact":
                        last_imp = e
                    else:
                        last_apex = e
                if take:
                    take_pts += new
                    take_ev += evs
                    take_raw[k].append((tf, det))
            if ev:
                cost.append((time.perf_counter() - t0) * 1000 / len(ev))

            if lock_d is not None and time.perf_counter() - last_check > 0.5:
                last_check = time.perf_counter()
                d = lock_d.try_lock()
                if d is not None:
                    b_delay = d
                    trk = Tracker3D(cg, R, t, b_delay, aliases)
                    bounce = BounceEvents()
                    recent.clear()
                    print(f"camB delay locked: {d*1000:+.2f} ms ({lock_d.result})")
                    lock_info = lock_d.result
                    lock_d = None
            frames = [c.latest() for c in cams]
            if any(f[2] is None or f[3] is None for f in frames):
                time.sleep(0.01)
                continue
            now = time.perf_counter()
            fresh = [q for q in recent if now - q["t"] < 1.0]
            fps_a = cams[0].stats()["fps"] or 120.0
            lock = len(fresh) / fps_a                  # share of the last second's camA frames with a 3D point
            if recent and now - recent[-1]["t"] < 0.1:
                q = recent[-1]
                p = q["p"] * 1000
                vtxt = "" if q["v"] is None else "   v %5.2f %5.2f %5.2f m/s" % tuple(q["v"])
                text = f"x {p[0]:6.0f} y {p[1]:6.0f} z {p[2]:6.0f} mm{vtxt}   reproj {q['reproj']:.2f}px"
            else:
                text = "no 3D ball"
            text2 = f"lock {lock*100:3.0f}%   tracker {np.median(cost) if cost else 0:.2f} ms/frame" + \
                    (f"   camB delay {b_delay*1000:+.2f} ms" if lock_d is None else "") + \
                    (f"   REC {len(take_pts)}" if take else "")
            text3 = ""
            if last_imp is not None and now - last_imp["t"] < 2.0:
                per = "-" if last_imp["period"] is None else f"{last_imp['period']*1000:.0f} ms"
                dr = "-" if last_imp["dxy"] is None else "%+.0f %+.0f mm" % tuple(1000 * np.array(last_imp["dxy"]))
                text3 = f"bounce: period {per}   drift {dr}"
                if last_apex is not None and last_apex["t"] > last_imp["t"] and last_apex["h"] is not None:
                    text3 += f"   apex {last_apex['h']*1000:.0f} mm above impact"
            views = []
            for c, f in zip(cams, frames):
                vis = cv2.cvtColor(cv2.resize(f[2], None, fx=0.5, fy=0.5), cv2.COLOR_GRAY2BGR)
                draw(vis, f[3][0], 0.5)
                cv2.putText(vis, stats_text(c) + ("  bg" if dets[c.index].background is not None else ""),
                            (10, 390), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
                views.append(vis)
            vis = np.hstack(views)
            cv2.putText(vis, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.putText(vis, text2, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 0, 255) if take else (0, 255, 255), 2)
            if text3:
                cv2.putText(vis, text3, (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
            if lock_d is not None:
                cv2.putText(vis, lock_d.status, (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 128, 255), 2)
            cv2.rectangle(vis, BTN[:2], BTN[2:], (40, 40, 160), -1)
            cv2.rectangle(vis, BTN[:2], BTN[2:], (255, 255, 255), 1)
            cv2.putText(vis, "redo calibration (r)", (BTN[0] + 12, BTN[1] + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (255, 255, 255), 2)
            cv2.imshow(win, vis)
            key = cv2.waitKey(5) & 0xFF
            if key == ord("b"):
                for c in cams:
                    dets[c.index].set_background(c.latest()[2])
            elif key == ord("n"):
                for d in dets.values():
                    d.set_background(None)
            elif key == ord("r") or ui["redo"]:
                # redo the camB delay calibration from scratch, locked or not (button or r)
                ui["redo"] = False
                lock_d, lock_info, b_delay = DelayLock(cg), None, CAMB_DELAY
                trk = Tracker3D(cg, R, t, b_delay, aliases)
                bounce = BounceEvents()
                recent.clear()
                last_imp = last_apex = None
                print("camB delay: calibration restarted; toss the ball through both views a few times")
            elif key == ord(" "):
                if not take:
                    take, take_pts, take_raw, take_ev = True, [], ([], []), []
                    take_dir = os.path.join(paths.RUNS, time.strftime("%Y%m%d-%H%M%S") + f"-track3d-{label}")
                    if recs:
                        os.makedirs(take_dir, exist_ok=True)
                        for r in recs:
                            r.start(take_dir)
                    print("take started:", take_dir)
                else:
                    take = False
                    vinfo = {r.name: r.stop() for r in recs} or None
                    save_take(take_dir, take_pts, take_raw, params, session, cg, b_delay,
                              lock_info if lock_d is None else "not locked", take_ev, vinfo)
            elif key == ord("q"):
                if take:
                    vinfo = {r.name: r.stop() for r in recs} or None
                    save_take(take_dir, take_pts, take_raw, params, session, cg, b_delay,
                              lock_info if lock_d is None else "not locked", take_ev, vinfo)
                break
    finally:
        for c in cams:
            c.close()
        cv2.destroyAllWindows()


def main(argv=None, on_point=None):
    ap = argparse.ArgumentParser(prog="bouncer track", description=__doc__.split("\n\n")[0])
    ap.add_argument("--session", help="calib/<session> with calibration.toml and world_frame.npz (default: the "
                                      "newest one; it must have been calibrated at the capture mode)")
    ap.add_argument("--label", default="take")
    ap.add_argument("--thresh", type=int, help="override the saved brightness cutoff")
    ap.add_argument("--replay", nargs="+", help="saved ball_bounce take folder(s) instead of live cameras")
    ap.add_argument("--swap", action="store_true", help="replay: left/right.npz are camB/camA (pre-fix takes)")
    ap.add_argument("--b-delay-ms", type=float,
                    help="fix camB's timestamp delay relative to camA instead of measuring it (live: from "
                         "calibration tosses, then locked; replay: from the whole take)")
    ap.add_argument("--video", nargs="?", const=0.5, type=float,
                    help="live: save both cameras' frames with each take (<cam>.avi, MJPG gray) at this scale "
                         "(default 0.5, i.e. 640x400)")
    ap.add_argument("--no-alias", action="store_true", help="don't try camB at +/- one frame (for comparison)")
    a = ap.parse_args(argv)
    session = a.session or latest_session()
    if session is None:
        ap.error(f"no calibration session in {paths.CALIB} (calibration.toml and world_frame.npz); pass --session")
    print(f"calibration: {session}")
    bd = None if a.b_delay_ms is None else a.b_delay_ms / 1000
    if a.replay:
        for run in a.replay:
            replay(run, session, a.swap, bd, not a.no_alias)
    else:
        live(session, a.label, a.thresh, bd, not a.no_alias, a.video, on_point)


if __name__ == "__main__":
    main()
