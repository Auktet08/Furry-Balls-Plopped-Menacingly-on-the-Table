"""Record a short clip with the frames kept, to see what the detector sees around each bounce.

    .venv/bin/python spike/ball_clip.py --label hand

ball_bounce.py keeps only the detections. This keeps the last few seconds of frames from both cameras (at half
resolution, with the detector's mask), and on stop writes, under runs/<time>-clip-<label><n>/:
    contacts.png   for each bounce (worst-tracked first), the frames from 4 before to 4 after contact,
                   cropped around the ball. Red = pixels the detector counts as foreground (the mask),
                   green circle = the blob it picked as the ball, "--" = no ball accepted in that frame.
    behind_the_scenes.mp4  both cameras side by side, plain footage, real speed (half resolution, 120 fps)
    detector_slowmo.mp4    the same with the detector overlay, slowed to 30 fps (4x slow motion)
    <cam>_frames.npz  the raw half-res frames and the background, for spike/replay.py (tune the detector)

Keys: b background (ball and paddle/book out of view), space = save the last --seconds (default 10) right
now, so you can finish bouncing and walk to the keyboard. q quit.
Memory: ~0.3 MB per frame per camera (half-res frame + packed mask), ~0.8 GB for 10 s of both cameras.
"""

import argparse
import time

import cv2
import numpy as np

from ball_bounce import RUNS, find_impacts, fit_arcs, impact_between, poly_at
import _path  # noqa: F401  (the repository root on sys.path, for the bouncer package)
from bouncer.vision.camera import HEIGHT, WIDTH, open_pair, stats_text
from bouncer.vision.detector import BallDetector, DetectParams, draw

CLIP_S = 10
FPS = 120
HALF = 0.5
CROP = 220      # crop size in half-res px (440 px at full res) for the contact sheet
SIDE = 4        # frames shown on each side of a contact


def overlay(gray_s, mask_s, det):
    """mask_s: half-res mask, or np.packbits of one (as stored in the buffer, to save memory)."""
    if mask_s.ndim == 1:
        mask_s = np.unpackbits(mask_s, count=gray_s.size).reshape(gray_s.shape)
    img = cv2.cvtColor(gray_s, cv2.COLOR_GRAY2BGR)
    red = img.copy()
    red[mask_s > 0] = (0, 0, 255)
    img = cv2.addWeighted(img, 0.55, red, 0.45, 0)
    draw(img, det, HALF, color=(0, 255, 0))
    return img


def contact_sheet(name, frames, max_rows=8):
    """frames: [(t, gray_s, mask_s, det)]. Returns (image, n_contacts)."""
    t = np.array([f[0] for f in frames])
    ok = np.array([f[3] is not None for f in frames])
    if ok.sum() < 20:
        return None, 0
    td = t[ok]
    vd = np.array([f[3].v for f in frames if f[3] is not None])
    ud = np.array([f[3].u for f in frames if f[3] is not None])
    imps = find_impacts(td, vd)
    arcs = fit_arcs(td, vd, imps)
    rows = []
    for k, i in enumerate(imps):
        a, b = arcs[k], arcs[k + 1]
        ti = impact_between(a, b, td[i]) if a is not None and b is not None else td[i]
        level = float(poly_at(a, ti)) if a is not None else vd[i]
        win = (t > ti - 0.02) & (t < ti + 0.02)
        cov = ok[win].mean() if win.any() else 0.0
        rows.append((cov, ti, ud[i], level))
    rows.sort(key=lambda r: r[0])  # worst-tracked contacts first
    tiles = []
    for cov, ti, u, level in rows[:max_rows]:
        j0 = int(np.argmin(abs(t - ti)))
        cx, cy = int(u * HALF), int(level * HALF)
        x0 = int(np.clip(cx - CROP // 2, 0, frames[0][1].shape[1] - CROP))
        y0 = int(np.clip(cy - CROP // 2, 0, frames[0][1].shape[0] - CROP))
        row = []
        for j in range(j0 - SIDE, j0 + SIDE + 1):
            if not 0 <= j < len(frames):
                row.append(np.zeros((CROP, CROP, 3), np.uint8))
                continue
            tj, g, m, d = frames[j]
            tile = overlay(g, m, d)[y0:y0 + CROP, x0:x0 + CROP].copy()
            lab = f"{1000 * (tj - ti):+.0f}ms " + (f"r{d.r:.0f} c{d.circ:.2f}" if d else "--")
            cv2.putText(tile, lab, (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
            cv2.rectangle(tile, (0, 0), (CROP - 1, CROP - 1), (80, 80, 80), 1)
            row.append(tile)
        strip = np.hstack(row)
        head = np.zeros((22, strip.shape[1], 3), np.uint8)
        cv2.putText(head, f"{name}  contact at {ti - t[0]:.2f} s   ball found in {100 * cov:.0f}% of frames within +-20 ms",
                    (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        tiles.append(np.vstack([head, strip]))
    return (np.vstack(tiles) if tiles else None), len(rows)


def video_writer(path, fps, size):
    """H.264 (plays in QuickTime and browsers) if this OpenCV build can write it, else MPEG-4."""
    for cc in ("avc1", "mp4v"):
        vw = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*cc), fps, size)
        if vw.isOpened():
            return vw
    raise RuntimeError(f"cannot write {path}")


def write_videos(out, clips):
    """Side-by-side videos of both cameras, paired by timestamp on the first camera's frames.
    behind_the_scenes.mp4  plain camera footage at real speed (120 fps)
    detector_slowmo.mp4    with the detector overlay, at 1/4 speed (30 fps)"""
    clips = [c for c in clips if c]
    if not clips:
        return
    master = max(clips, key=len)
    ts = [np.array([f[0] for f in c]) for c in clips]
    t0 = master[0][0]
    h, w = master[0][1].shape
    plain = video_writer(out / "behind_the_scenes.mp4", FPS, (w * len(clips), h))
    slow = video_writer(out / "detector_slowmo.mp4", 30, (w * len(clips), h))
    for t, *_ in master:
        a, b = [], []
        for c, tc in zip(clips, ts):
            _, g, m, d = c[int(np.argmin(np.abs(tc - t)))]
            a.append(cv2.cvtColor(g, cv2.COLOR_GRAY2BGR))
            b.append(overlay(g, m, d))
        stamp = f"{t - t0:6.3f} s"
        fa, fb = np.hstack(a), np.hstack(b)
        cv2.putText(fb, stamp + "  (1/4 speed; red = detector mask, green = ball)", (10, h - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
        plain.write(fa)
        slow.write(fb)
    plain.release()
    slow.release()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cams", type=int, nargs=2, help="OpenCV indexes, left then right (default: auto)")
    ap.add_argument("--label", default="clip")
    ap.add_argument("--seconds", type=float, default=CLIP_S, help="how many seconds before the key press to save")
    args = ap.parse_args()
    keep = args.seconds

    params = DetectParams.load()
    detectors = {}

    def factory(i):
        detectors[i] = BallDetector(params)

        def process(gray):
            det, mask = detectors[i](gray)
            small = cv2.resize(mask, None, fx=HALF, fy=HALF, interpolation=cv2.INTER_NEAREST)
            return det, cv2.resize(gray, None, fx=HALF, fy=HALF), np.packbits(small > 0)
        return process

    cams = open_pair(args.cams, process_factory=factory, history_len=int((keep + 2) * FPS))
    names = ["left", "right"]
    win = f"ball_clip (b background, space = save the last {keep:g} s, q quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    n = 0
    print(f"settings: {vars(params)}")
    try:
        while True:
            views = []
            for c in cams:
                _, _, gray, res = c.latest()
                if res is None:
                    views.append(np.zeros((int(HEIGHT * HALF), int(WIDTH * HALF), 3), np.uint8))
                    continue
                det, g, m = res
                v = overlay(g, m, det)
                bg = "  bg" if detectors[c.index].background is not None else "  NO BG (press b)"
                cv2.putText(v, stats_text(c) + bg, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                views.append(v)
            img = np.hstack(views)
            cv2.putText(img, f"buffering the last {keep:g} s - press space to save them", (10, img.shape[0] - 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            cv2.imshow(win, img)
            key = cv2.waitKey(15) & 0xFF
            if key == ord("b"):
                for c in cams:
                    detectors[c.index].set_background(c.latest()[2])
                print("background captured")
            elif key == ord(" "):
                t1 = time.perf_counter()
                t0 = t1 - keep
                # Copy both cameras' frames first: the reader threads keep filling their ring buffers while the
                # files are written, which would otherwise push the clip out of the buffer.
                clips = [[(t, r[1], r[2], r[0]) for _, t, r in c.history_since(0) if t0 <= t <= t1] for c in cams]
                n += 1
                out = RUNS / f"{time.strftime('%Y%m%d-%H%M%S')}-clip-{args.label}{n}"
                out.mkdir(parents=True, exist_ok=True)
                print(f"saving the last {keep:g} s ...")
                write_videos(out, clips)
                sheets = []
                for nm, c, frames in zip(names, cams, clips):
                    if not frames:
                        continue
                    # Raw frames and the background, for spike/replay.py to re-run the detector with other settings.
                    bgd = detectors[c.index].background
                    np.savez_compressed(out / f"{nm}_frames.npz", t=np.array([f[0] for f in frames]),
                                        gray=np.stack([f[1] for f in frames]),
                                        background=(cv2.resize(bgd, None, fx=HALF, fy=HALF) if bgd is not None
                                                    else np.zeros(0, np.uint8)))
                    sheet, nc = contact_sheet(nm, frames)
                    print(f"{nm}: {len(frames)} frames, {nc} contacts")
                    if sheet is not None:
                        sheets.append(sheet)
                if sheets:
                    wmax = max(s.shape[1] for s in sheets)
                    sheets = [np.pad(s, ((0, 10), (0, wmax - s.shape[1]), (0, 0))) for s in sheets]
                    cv2.imwrite(str(out / "contacts.png"), np.vstack(sheets))
                print("saved", out)
            elif key == ord("q"):
                break
    finally:
        for c in cams:
            c.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
