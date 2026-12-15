# Stereo calibration with aniposelib and an iPad ChArUco board

This is the step-by-step procedure for plan step R5 (intrinsics and the camera-to-camera transform). The main plan, `docs/plans/2026-12-12-1722-feat-ur5e-bouncer-home-to-lab-plan.md`, keeps the requirements and gates, and this file describes how to meet them. Camera facts are in `CAMERAS.md`.

- **Written:** 2026-12-13. It's a revised version of an outside draft, checked against this repo and against the aniposelib-pytorch 1.1.0 source from PyPI.
- **Status (2026-12-13): done. R5 gate passed.** The calibration to use is `calib/20261213-161233/calibration.toml`. Results, decisions and what to carry into the next session are in "Results (2026-12-13)" below. Step 5 (desk frame) done the same day: `calib/20261213-161233/world_frame.npz`, floor residual 1.12 mm (see Results).
- **Change from the main plan:** the target is a ChArUco board shown on an iPad Pro 11" (2388×1668, 264 PPI), not a printed board. The screen has a known pixel pitch and flat glass, so the "measure the print" and "mount it flat" steps in R5 are replaced by a ruler check.


## Results (2026-12-13)

**Calibration in use:** `calib/20261213-161233/calibration.toml` (with `calibration.report.json`). 73 still pairs plus a floor pair, 1280×800, frames rotated 180° by `cams.py`, camera order camA, camB.

| Check | Result | Pass mark |
|---|---|---|
| Verdict | `ok`, no rule above `ok` | not `fail` |
| Reprojection (bundle adjustment) | 0.13 px median, 0.31 px p90 (camA 0.135, camB 0.130) | < 1 px |
| Coverage | both cameras, one connected component; lens fit used 62 views (camA), 49 (camB) | both covered |
| Baseline | 792.3 mm calibrated, 790 mm by tape | within 5–10 mm |
| Gravity | median 10.15 m/s² over 6 drops, reprojection 0.4–0.6 px; with a drag term, g = 9.70 | ~9.8 |
| Intrinsics | camA fx 920.3, fy 920.6, cx 643.1, cy 401.2; camB fx 915.9, fy 915.8, cx 643.4, cy 409.1 px | fx near the 933 px spec |
| Lens model | pinhole, no distortion terms, for both (aniposelib's held-out ladder; k1k2 was no better) | |
| Desk frame (Step 5) | floor residual 1.12 mm over 15 corners, floor reprojection 0.42 px; cameras 0.37 m (camA) and 0.31 m (camB) above the board face. `world_frame.npz`, from the floor pair in `calib/20261213-170130` | < 2 mm |
| Static check (optional) | **passed.** Ball resting on the iPad: z 22.1 mm (expect 20). Ball on the Classico jar (about 6.5 in = 165 mm tall, user's measurement): z 186.1 mm (expect ~185). Rise 164 mm vs 165. sd < 0.1 mm, reprojection 0.15–0.45 px. (The main plan's 17.3 cm jar height was wrong.) Log: `calib/20261213-161233/static_check.csv`, script `calib/static_check.py` | a few mm |
| Geometry | cameras toed in ~41° (mostly yaw); camB ~746 mm to camA's image-left and ~264 mm ahead along camA's axis | |

**Gravity and drag.** The 3% high median is air drag, not scale: rising windows read 10.31 m/s², near-apex 9.97, falling 9.93. A fit of a_down = g − k|v|v_down gives g = 9.70 and a terminal speed of 6.4 m/s (rough; clean windows only reach ~1 m/s). At bounce speeds (2–4 m/s) drag is ~0.5–2 m/s², which matters for a trajectory predictor; per minimal-first, add it only when predictions are shown to miss.

**Camera names and sides (settled by hand test).** camA = `0x1100000c456366` (`CAM_A_UID`), OpenCV index 0, left panel in every viewer. camB = `0x1400000c456366` (`CAM_B_UID`), index 1, right panel. Facing the cameras, A is on the left; from behind the bar, B is on the left. "cam0/cam1", "index 0/1" and LEFT_UID/RIGHT_UID are retired. Details in `CAMERAS.md` §6.

**Bugs and gotchas found:**
- **Camera order could swap between runs (fixed in `cams.find_arducams`).** ffmpeg's device order changes between calls; OpenCV's doesn't (it sorts by unique ID). The fix ranks each ID in the sorted ID list. Runs before the fix may be swapped: the calibration session is correct, the gravity takes `runs/20261213-1627*`/`1628*-gravity*` are swapped (`gravity3d.py --swap`). **Symptom: stereo reprojection of tens of px.**
- **`spike/ball_bounce.py --baseline` stereo is invalid on this rig.** It assumes parallel cameras; with ~41° toe-in it read g = 28–185. Its per-camera numbers still hold. Use `calib/gravity3d.py` instead.
- **Detection is limited by distance, not focus.** Both cameras decode 12 of 12 markers up close and 4–8 at ~1 m. The first session (`calib/20261213-155944`) failed on camB for that reason (its poses were far for camB). aniposelib's detector is already tuned for small markers; offline tuning plus 2× upscaling roughly doubled usable distant views in a test, but wasn't needed.
- The first live check that seemed to show camA re-aimed was wrong: the user confirmed nothing moved.

**Files from this session:**
- `calib/make_ipad_charuco.py`, `calib/charuco_ipad_11_pro.png`: the board.
- `calib/record_calib.py`: recorder. Left click/SPACE = pair, right click/`f` = floor pair, `q` = quit; Tink/Basso sounds; live per-camera marker counts (aim for 4+, 6+ is better).
- `calib/run_calib.py`: calibration (Step 4).
- `calib/desk_frame.py`: Step 5. `desk_frame.py calib/<session> [calib/<floor-session>]` writes `<session>/world_frame.npz` (`p_desk = R @ p_m + t`, metres, Z up, origin at the board centre). The first floor pair (in the calibration session) was too far and oblique for camA (3 corners); it was retaken nearer, flat and face up, in `calib/20261213-170130` (15/15 corners in both).
- `calib/static_check.py`: live static check in the desk frame (SPACE logs, `q` saves the last frames). It uses a cutoff of 180 with **no background**: with the background on, the saved cutoff of 102 lost the ball over the bright iPad, because the ball is only ~95 grey levels brighter than it.
- `calib/gravity3d.py`: gravity check from `ball_bounce.py` takes, triangulated with the calibration.
- `.venv-calib`: aniposelib-pytorch 1.1.0, OpenCV 4.14, torch 2.15. Tracking scripts still run from `.venv` (OpenCV 5.1); both open the cameras in the same order.

**If the calibration has to be redone** (a camera moved or a lens turned): same procedure; record 60–80 pairs, mostly 0.5–0.8 m from the cameras, with 4+ markers in each camera that sees the board; check with `run_calib.py`, the tape and `gravity3d.py`.

---

## What changed from the outside draft, and why

| Draft | This version | Reason |
|---|---|---|
| 640×480 | **1280×800**, the tracking mode | R5 says to calibrate in the tracking mode. Whether 640×480 is cropped or scaled from the 16:10 sensor is unknown. At 1280×800 a 26 mm marker is about 24 px at 1 m. |
| `board.draw(size)` | `board.draw(size, margin=0)` | By default, `draw` puts a half-square border inside the size you ask for (`boards.py:407-416`). That draws 288 px squares, not 360 px, so the declared square size is 25% too large. |
| `cv2.VideoCapture(0/1)`, no rotation | `spike/cams.py` (`open_pair`) | Both boards report the same serial number. `cams.py` orders the cameras camA, camB by USB port ID and rotates each frame 180°. The calibration must use the same order and rotation as the tracker. |
| Grab the latest frame at 30 Hz while the board moves; save as mp4v | **Hold the board still, press a key**, save the pair only if the two frames arrived < 2 ms apart; save **PNG** | The cameras free-run, so their exposures can be up to ~8 ms apart, and 4.1% of frames arrive late (gaps up to 55 ms). mp4v compresses the MJPG frames a second time and softens the corners. |
| Turn the lens to focus, then hot glue | **Check focus at 1–1.5 m first.** If you refocus, lock with tape. | The user decided not to turn either lens (`CAMERAS.md` §6). Glue can't be undone, and Arducam may already glue the threads. |
| Separate USB ports required | Optional | Both cameras already streamed 1280×800 at 120 fps through one hub. |
| Lock exposure with `uvc-util` before calibrating | Optional for calibration | Exposure doesn't change the geometry, and still poses don't blur. Manual exposure for tracking is add-when-it-fails (R3, changed 2026-12-13). |
| `pip install aniposelib-pytorch opencv-contrib-python` into the project venv | Separate venv, `aniposelib-pytorch` only | It requires `opencv-python<5` and torch. The project `.venv` has OpenCV 5.1, and opencv-python and opencv-contrib-python overwrite each other's `cv2` module. `cv2.aruco` is part of opencv-python ≥ 4.7. |
| `cam.get_rotation_matrix()`, `cam.get_tvec()` | `cam.get_extrinsics_mat()` | Those two methods don't exist. The real ones return torch tensors. |
| Desk-frame flip branch | Fixed axis convention plus an assert | After the flip, the draft computed the residual against the unflipped points. |
| Desk frame as a required step | Optional | The lab needs the bar-to-robot calibration (R19), and the plan takes gravity's direction from the ball arcs. |

---

## Step 0: Before you start

- **Machine.** The scripts assume the MacBook, because `cams.py` finds the cameras by ID only on macOS. On the Windows laptop, first do the main plan's step 2 (camera order and orientation on Windows). The calibration is valid on either computer as long as the mode (1280×800 MJPG), the rotation and the left/right order are the same.
- **Focus check (main plan, step 3).** With `.venv/bin/python spike/cam_check.py`, look at a detailed target at 1–1.5 m. If one camera is visibly soft, decide now whether to refocus. A lens turned after calibrating makes the calibration invalid.
- **Bar.** Tighten everything and strain-relieve the cables, so a pulled cable can't twist a camera. Don't touch the bar between recording and the checks.
- **Close other capture programs.** A capture left running can drop a camera to about 1 fps (`CAMERAS.md` §6).

## Step 1: Separate venv (5 min)

```bash
cd ~/localdev/ur5e-bouncer
uv venv .venv-calib --python 3.12
uv pip install --python .venv-calib aniposelib-pytorch
.venv-calib/bin/python -c "import aniposelib, cv2; print(aniposelib.__file__, cv2.__version__)"
```

aniposelib-pytorch depends on a placeholder package called `aniposelib==0.0.1` that contains no code, and it imports as `aniposelib` itself. Don't install the old mainline `aniposelib` into this venv. `cams.py` only needs cv2 and numpy, so the recorder runs from this venv too. `find_arducams()` calls `ffmpeg`, which must be on PATH.

## Step 2: Make the iPad board (10 min)

6 × 4 squares, 360 px squares, 270 px markers, DICT_4X4_50. The board is 2160×1440 px, centred on the 2388×1668 screen with a 114 px white border.

- Square: 360 × 25.4 / 264 = **34.636 mm**
- Marker: 270 × 25.4 / 264 = **25.977 mm**
- Board span: 207.8 × 138.5 mm

```python
# calib/make_ipad_charuco.py
import cv2
import numpy as np
import aniposelib as al

IPAD_W, IPAD_H, PPI = 2388, 1668, 264.0
SQ_PX, MK_PX, COLS, ROWS = 360, 270, 6, 4
sq_mm, mk_mm = SQ_PX * 25.4 / PPI, MK_PX * 25.4 / PPI

board = al.CharucoBoard(COLS, ROWS, square_length=sq_mm, marker_length=mk_mm,
                        marker_bits=4, dict_size=50, units="mm")

img = board.draw((COLS * SQ_PX, ROWS * SQ_PX), margin=0)   # margin=0: squares are exactly SQ_PX
if img.ndim == 3:
    img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
assert img.shape == (ROWS * SQ_PX, COLS * SQ_PX), img.shape

canvas = np.full((IPAD_H, IPAD_W), 255, np.uint8)
y0, x0 = (IPAD_H - img.shape[0]) // 2, (IPAD_W - img.shape[1]) // 2
canvas[y0:y0 + img.shape[0], x0:x0 + img.shape[1]] = img
cv2.imwrite("calib/charuco_ipad_11_pro.png", canvas)

# Self-check: the board must be detected in its own image.
corners, ids = board.detect_image(cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR))
print(f"square={sq_mm:.3f} mm marker={mk_mm:.3f} mm, self-detect: {len(ids)} of {(COLS-1)*(ROWS-1)} corners")
```

Expect 15 of 15 corners. The board has an even number of rows, so the checkerboard phase depends on `legacy_pattern`. Drawing and detecting with the same `CharucoBoard` object keeps the two consistent. Don't mix in a board image made by another tool.

**iPad display checklist:**
- AirDrop the PNG and open it in Photos full screen. Tap once to hide the bars and don't pinch-zoom.
- True Tone, Auto-Brightness and Night Shift off. Auto-Lock: Never. Guided Access stops stray touches.
- Brightness 35–50%. No lamp reflecting in the glass toward the cameras.
- **Ruler check (required).** One square should be 34.6 mm, and 6 squares 207.8 mm. If not, Photos is scaling the image: stop and fix that, because any scale error goes straight into the baseline.

## Step 3: Record still pose pairs (15 min)

```python
# calib/record_calib.py   run: .venv-calib/bin/python calib/record_calib.py
# Hold the iPad still first, then
#   left click (anywhere in the window) or SPACE: capture a pair
#   right click or f: capture the floor pair
#   q: quit
# Big "A n" / "B n": markers each camera decodes right now (of 12). Aim for 6+ in every camera that sees the board.
# A "Tink" sound means saved, a "Basso" sound means no pair within 2 ms (click again).
import os, subprocess, sys, time
import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "spike"))
from cams import open_pair, stats_text   # camA, camB by USB port ID, 180° rotation, 1280x800 @ 120

OUT = os.path.join("calib", time.strftime("%Y%m%d-%H%M%S"))
MAX_DT = 0.002          # the two frames' arrival times must be within 2 ms
for d in ("camA", "camB"):
    os.makedirs(os.path.join(OUT, d), exist_ok=True)
log = open(os.path.join(OUT, "pairs.csv"), "w")
log.write("name,t0,t1,dt_ms\n")

cams = open_pair()
time.sleep(1.0)
n = 0

def grab_pair(timeout=1.0):
    """Wait for a fresh pair whose arrival times are within MAX_DT."""
    end = time.perf_counter() + timeout
    last = (cams[0].latest()[0], cams[1].latest()[0])
    while time.perf_counter() < end:
        s0, t0, f0, _ = cams[0].latest()
        s1, t1, f1, _ = cams[1].latest()
        if (s0, s1) != last and f0 is not None and f1 is not None and abs(t0 - t1) < MAX_DT:
            return f0.copy(), f1.copy(), t0, t1
        last = (s0, s1)
        time.sleep(0.001)
    return None

def beep(ok):
    snd = "Tink" if ok else "Basso"
    subprocess.Popen(["afplay", f"/System/Library/Sounds/{snd}.aiff"])

clicked = []   # mouse clicks queued by the window callback, handled in the main loop

def on_mouse(event, x, y, flags, param):
    if event == cv2.EVENT_LBUTTONDOWN:
        clicked.append(ord(" "))
    elif event == cv2.EVENT_RBUTTONDOWN:
        clicked.append(ord("f"))

def save(name, pair):
    f0, f1, t0, t1 = pair
    assert f0.shape == (800, 1280) and f1.shape == (800, 1280), (f0.shape, f1.shape)  # macOS once gave 1280x720
    cv2.imwrite(os.path.join(OUT, "camA", name + ".png"), f0)
    cv2.imwrite(os.path.join(OUT, "camB", name + ".png"), f1)
    log.write(f"{name},{t0:.6f},{t1:.6f},{(t0 - t1) * 1000:.2f}\n"); log.flush()
    print(f"saved {name}  dt {(t0 - t1) * 1000:+.2f} ms")

ARUCO = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
                                cv2.aruco.DetectorParameters())

def n_markers(gray):
    """Markers decoded in this frame (the board has 12). Under ~6 means the corners won't be usable."""
    _, ids, _ = ARUCO.detectMarkers(gray)
    return 0 if ids is None else len(ids)

WIN = "calib recorder (camA | camB)"
cv2.namedWindow(WIN)
cv2.setMouseCallback(WIN, on_mouse)
print(f"writing to {OUT}")
while True:
    _, _, f0, _ = cams[0].latest()
    _, _, f1, _ = cams[1].latest()
    if f0 is None or f1 is None:
        time.sleep(0.01); continue
    vis = cv2.resize(cv2.hconcat([f0, f1]), (1280, 400))
    cv2.putText(vis, f"{stats_text(cams[0])} | {stats_text(cams[1])}", (10, 390),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, 255, 1)
    cv2.putText(vis, f"pairs {n}", (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.5, 255, 3)   # readable from across the room
    # Live marker counts, so a pose one camera can't read is visible before clicking.
    cv2.putText(vis, f"A {n_markers(f0)}", (330, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.5, 255, 3)
    cv2.putText(vis, f"B {n_markers(f1)}", (970, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.5, 255, 3)
    cv2.imshow(WIN, vis)
    key = cv2.waitKey(1) & 0xFF
    if clicked:
        key = clicked.pop(0)
    if key in (ord(" "), ord("f")):
        pair = grab_pair()
        if pair is None:
            print("no pair within 2 ms; try again"); beep(False)
        elif key == ord(" "):
            save(f"{n:04d}", pair); n += 1; beep(True)
        else:
            save("floor", pair); beep(True)
    elif key == ord("q"):
        break

for c in cams:
    c.close()
cv2.destroyAllWindows()
```

`t` is when the frame arrived, not when it was exposed. The measured difference in pipeline delay between the cameras is +0.3 ms ± 1.1 ms (`CAMERAS.md` §4). That's why each pose is still held: then the exposure phase doesn't matter.

**Poses to capture, 40–60 pairs** (the passing session used 73). Watch the live A/B marker counts: both cameras read 12 of 12 up close but only 4–8 at ~1 m, so keep most poses at 0.5–0.8 m and save a pose when each camera that sees the board shows 4 or more. Being in the frame is fine; keep fingers off the board.
- **Corners and edges of each image (about 20).** Hold the iPad at about 0.5–0.7 m so it fills roughly 25–35% of one view. Cover all four corners and the edges of each camera, tilted ±30–45°. These pairs set the lens distortion. A pair where only one camera sees the board still counts toward that camera's intrinsics.
- **Shared volume (about 30).** Positions where both cameras see the board, spread over the bounce volume: low to about 60 cm up, left/right, near/far. Tilt pitch, roll and yaw by ±30–45°. Don't hold the board square to the bar every time.
- **Floor pair (optional, right click or `f`):** the iPad flat and face up at the centre of the bounce zone, with both cameras seeing it. Used only in Step 5. If the floor is out of view, a level box works; measure the screen's height above the floor and add it to z in Step 5.

The iPad is smaller than the Letter sheet the main plan calls too small. Up close it's also inside the lens's rated 1 m minimum focus distance, so the corners may look soft. Get many edge and corner pairs to make up for it. Pairs whose corners look blurry can be deleted.

## Step 4: Calibrate (10 min)

```python
# calib/run_calib.py   run: .venv-calib/bin/python calib/run_calib.py calib/<session>
import glob, os, sys
import numpy as np
import aniposelib as al

SES = sys.argv[1]
PPI = 264.0
SQ_MM, MK_MM = 360 * 25.4 / PPI, 270 * 25.4 / PPI
board = al.CharucoBoard(6, 4, square_length=SQ_MM, marker_length=MK_MM,
                        marker_bits=4, dict_size=50, units="mm")

def to_np(x):
    return x.detach().cpu().numpy() if hasattr(x, "detach") else np.asarray(x)

# Same file list order in both cameras, so framenum k is the same moment in both.
names = sorted(os.path.basename(p) for p in glob.glob(os.path.join(SES, "camA", "[0-9]*.png")))
rows = [board.detect_images([os.path.join(SES, c, n) for n in names]) for c in ("camA", "camB")]
print({c: len(r) for c, r in zip(("camA", "camB"), rows)}, "of", len(names), "pairs with a board")

cgroup, res = al.calibrate_from_board(
    rows, board, cam_names=["camA", "camB"],                 # camA = CAM_A_UID, camB = CAM_B_UID (cams.NAMES)
    out=os.path.join(SES, "calibration.toml"),
    options={"sizes": [[1280, 800], [1280, 800]]},            # needed when passing rows instead of videos
)
print(res.summary())

# Baseline: distance between the two camera centres, in mm.
centres = []
for cam in cgroup.cameras:
    M = to_np(cam.get_extrinsics_mat())                       # world -> camera, 4x4
    R, t = M[:3, :3], M[:3, 3]
    centres.append(-R.T @ t)
print(f"baseline {np.linalg.norm(centres[0] - centres[1]):.1f} mm")
for cam in cgroup.cameras:
    print(cam.get_name(), "K =\n", to_np(cam.get_camera_matrix()))
```

If `options={"sizes": ...}` is rejected, look up the expected format of `sizes` in `W1_DEFAULTS` (`aniposelib/workflows/calibration.py`). It also writes `calibration.report.json` next to the TOML.

## Step 5 (optional): Desk frame, Z up

Only for the home ball checks. It isn't carried into the lab.

```python
# append to run_calib.py, or run separately after loading the CameraGroup from calibration.toml
import cv2
floor = [cv2.imread(os.path.join(SES, c, "floor.png")) for c in ("camA", "camB")]
det = []
for img in floor:
    corners, ids = board.detect_image(img)
    det.append(dict(zip(ids.ravel().tolist(), corners.reshape(-1, 2))))
common = sorted(set(det[0]) & set(det[1]))
assert len(common) >= 6, f"only {len(common)} shared floor corners; retake the floor pair"

p2d = np.array([[det[0][i] for i in common], [det[1][i] for i in common]])   # (2, N, 2)
p_cam = to_np(cgroup.triangulate(p2d)) / 1000.0                              # (N, 3), metres

# Board corners in a desk frame: ids are row-major, x fastest (aniposelib CharucoBoard docstring).
# OpenCV's board y runs down the rows, so z = x × y points into the screen. Negating y puts
# z up, out of a face-up iPad. Origin at the board centre.
nx, ny, sq = 6 - 1, 4 - 1, SQ_MM / 1000.0
p_desk = np.array([[(i % nx - (nx - 1) / 2) * sq, -(i // nx - (ny - 1) / 2) * sq, 0.0] for i in common])

mc, md = p_cam.mean(0), p_desk.mean(0)
U, _, Vt = np.linalg.svd((p_cam - mc).T @ (p_desk - md))
D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
R = Vt.T @ D @ U.T
t = md - R @ mc

cam_z = [(R @ (c / 1000.0) + t)[2] for c in centres]
assert min(cam_z) > 0, f"cameras below the desk ({cam_z}); the corner-id convention is wrong, don't flip silently"
err_mm = np.linalg.norm(p_cam @ R.T + t - p_desk, axis=1).mean() * 1000
print(f"floor residual {err_mm:.2f} mm over {len(common)} corners; camera heights {np.round(cam_z, 3)} m")
np.savez(os.path.join(SES, "world_frame.npz"), R=R, t=t)
```

## Step 6: Gate (don't skip)

1. **Calibration report:** a verdict that isn't `fail`, median reprojection error under 1 px (expect 0.2–0.6), and both cameras covered. If you ran Step 5, the floor residual is under 2 mm.
2. **Scale:** the baseline from Step 4 is close to a tape measurement between the lens centres. A tape is only good to a few mm (main plan step 1), so 5–10 mm of disagreement is fine. A 25% or 10× miss means the square size was entered wrong.
3. **Gravity (main check, from the main plan's R5):** record a few drops with `.venv/bin/python spike/ball_bounce.py --label gravity` (press `b`, then SPACE to start and stop each take), then run `.venv-calib/bin/python calib/gravity3d.py calib/<session>/calibration.toml runs/<take> ...`. The |a| median should be about 9.8–10.2 m/s² (drag pushes it up a little) with reprojection under ~1 px. Don't use `ball_bounce.py --baseline`: it assumes parallel cameras. (The ~1.2 `Z_g / Z_size` ratio in `ball_bounce.py` comes from its uncalibrated 933 px focal length and is unaffected by this calibration.)
4. **Record the results** in `CAMERAS.md` §4 ("Intrinsics and distortion per camera") and the main plan's status, including the session folder name.

**Optional static check** (needs the Step 5 desk frame and a short triangulation script using `cgroup.triangulate` on `detect.py` centroids): a ball resting at the centre of the bounce zone reads about (0, 0, 0.02) m, and lifted 30 cm on a ruler it reads z ≈ 0.32 m.

### Manual exposure on macOS (for tracking, only if auto exposure fails: R3)

OpenCV can't set exposure on macOS (`CAMERAS.md` §4). `uvc-util` might. It's untested on the B0332, and it has to be built from source (github.com/jtfrey/uvc-util).

```bash
uvc-util --list-devices
uvc-util -I 0 -s auto-exposure-mode=1          # 1 = manual in the UVC spec
uvc-util -I 0 -s exposure-time-abs=15          # UVC units are 100 µs: 15 = 1.5 ms
uvc-util -I 0 -g exposure-time-abs             # read it back; Hexa-Bouncer saw reads return defaults
```

Repeat for `-I 1`. The uvc-util indexes are not the OpenCV indexes, so check which camera is which. Record whether the setting holds in `CAMERAS.md` §4.

## Troubleshooting

- **No board found:** test `board.detect_image` on one saved PNG first. Usually it's glare on the glass: lower the brightness, or move or tilt the lamp.
- **One camera's reprojection error is high:** that's an intrinsics problem (blur, too few corner and edge views, a lens touched), not sync. Look at that camera's pairs.
- **Both cameras look fine alone but the stereo fit is poor:** the bar moved, or pairs were taken while the board moved. Check `pairs.csv` for large `dt_ms` and delete the suspect pairs.
- **Verdict reports disconnected components:** too few pairs where both cameras see the board. Add shared-volume pairs.
- **`uncovered_cameras` for one camera:** it read too few markers, usually because the board was too far from it. Check the per-image corner counts, then re-record closer.
- **Triangulated points reproject tens of px off:** the camera order is swapped (see Results). Check `cams.find_arducams()` returns camA's index first.

## After this

The tracker that loads `calibration.toml` is the next piece of work. Following the plan's minimal-first rule, start with timestamp pairing and plain triangulation (`cgroup.triangulate` on the ball centres; the lens model has no distortion, so no undistortion step). `calib/gravity3d.py` already does the offline version: interpolate camB's 2D track to camA's timestamps, then triangulate. Add drag or a Kalman filter only if that's shown to fall short. Manual exposure (below) is untested on macOS; per R3 (2026-12-13) it's added only if auto exposure is shown to fail.

### Tracker, first version (started 2026-12-13): `spike/track3d.py`

Run from `.venv-calib` (it needs aniposelib). Live: `.venv-calib/bin/python spike/track3d.py --label <name>` (b background, SPACE start/stop a take, q quit). Offline: `--replay runs/<take> [--swap]` on any `ball_bounce.py` take.

- **Method (minimal):** the 2D detector per camera (saved `detect_params.json`), each camA detection paired with camB's track interpolated to camA's timestamp (both neighbours within 10 ms, as in `gravity3d.py`), `cg.triangulate` (it applies the toml's k1/k2), desk frame from `world_frame.npz`, velocity from a straight-line fit over the last 5 points of an unbroken run. No gating, filter, drag or prediction. Pairing waits for camB's next frame: up to ~8 ms extra latency.
- **Note:** the report's lens ladder chose `pinhole`, but `calibration.toml` carries small k1/k2 (n_dist = 2, k1 ≈ 0.047, k2 ≈ −0.06), probably from the final bundle adjustment. `cg.triangulate` handles it; any hand-written triangulation must undistort first.
- **Replay check (2026-12-13, the 6 gravity takes, `--swap`):** same paired points as `gravity3d.py` (within 1–2 per take), reprojection 0.37–0.62 px, gravity along desk −Z: a_z median −9.97 to −10.26 m/s² (gravity3d |a| 9.88–10.20). Tracker cost ~0.1 ms per frame.
- **Known limits, to fix only if they're shown to matter:** the velocity is ~2 frames old (v_z reads ~0.2 m/s high under gravity); tracking through paddle contact depends on the detector (dark paddle face, plan R7); impact and apex events added later the same day (R9, below).
- **First live run (2026-12-13 17:30, takes `runs/20261213-1730*`–`1731*-track3d-toss`):** one resting-ball take, two toss takes, one ~25 s hand bounce. The tracker ran live at 120 fps with no problems, and gravity came out at a_z −9.5 to −9.7 m/s². But reprojection was 1.1–2.3 px median (p90 3–5 px), against 0.4–0.6 px in the replays, and it grew with ball speed (0.6 px slow, 3–6 px at 2–3 m/s).
  - **Cause 1: a timing offset between the cameras.** On this launch camB's frames were stamped 2.0–2.5 ms early relative to camA's (best shift per take; stable within a launch, −1.5 to −3.25 ms in 1.5 s windows). Corrected, the median falls to 0.41–0.55 px.
  - **The offset changes between launches:** the gravity takes (a different launch, `ball_bounce.py`) want +0.5 to +1.0 ms. A constant (`CAMB_DELAY`, now −2.25 ms) fits only one launch. On the gravity takes it doubles the reprojection and rejects 12–28% of points instead of 1–7%. **Open: estimate the offset per launch** (the per-take `camB_delay_ms_best` in `report.json` already measures it after the fact). This doesn't contradict the earlier +0.3 ms impact-timing result: that was a median over many takes and launches.
  - **Cause 2: short bad stretches.** Even with the offset corrected, 12–24% of points sat over 3 px: streaks of 5–8 frames at 3–12 px (one camera briefly delivering frames late) and a few frames at 100+ px (a different blob, hand or sleeve, in one camera). Smoothing the timestamps (a clock-line fit) didn't help. Added `REPROJ_MAX = 3 px`: points above it are flagged `ok = 0` in `track.csv` and kept out of the velocity fit and the stats. With the gate, accepted points are 0.41–0.55 px median, 1.1–1.3 px p90, and a_z is −9.77 to −10.02.
  - The resting-ball take reads 1.44 px even at rest (static check: 0.15–0.45 px with cutoff 180 and no background). Probably the blob shape at cutoff 102 with a background; not looked into.
- **Per-launch delay lock (decided 2026-12-13, user):** after each launch, the user makes a few calibration tosses through both views. The tracker (`DelayLock`) collects raw 2D detections and, once it has ≥ 150 moving camA detections, picks the delay with the lowest median reprojection over −6 to +6 ms (moving frames only). It locks only if that is < 1 px and the delays 2 ms either side are ≥ 1.5× worse. Then it shows "camB delay" on the status line and records it in each take's `report.json` (`delay_lock`). `r` re-measures. `--b-delay-ms` fixes it instead. Replay uses each take's own best delay.
  - **Offline check:** simulated on all 10 saved takes (two launches); the lock lands within 0.25 ms of the take's whole-take best every time, 5–18 s into the take (counting idle time before the tosses).
  - **Still open:** with the right delay, the track3d launch rejected 12–24% of points over 3 px, against 2–6% on the `ball_bounce.py` gravity launch. The live tracker's frames hiccup more, or that launch did; watch `rejected_share` on the next run.
- **Second live run (2026-12-13 17:46, `runs/20261213-174641`, `-174708-track3d-toss`): the lock doesn't work, because the offset isn't a single value.** It locked at +3.5 ms; the toss take's best was +4.5 ms and the hand-bounce take's −3.5 ms. The reprojection-vs-delay curve has **two minima about 8 ms apart (−3.75 and +4.25 ms), one frame interval** (the cameras ran at 124.5 fps this time). In 1 s windows the best delay jumps between them. Rejections: 25–32%.
  - **Reading:** some stretches of frames are stamped one frame late. `cams.py` stamps a frame when `cap.read()` returns. If the reader thread calls `read()` late (busy, or waiting on Python's GIL while the main thread draws and triangulates), it gets a frame that arrived up to one frame earlier, stamped late. This also explains the earlier 5–8-frame streaks at 3–12 px, and why the heavier live tracker rejects more than `ball_bounce.py` did (12–32% against 2–6%). Not yet proven.
  - **OpenCV gives no capture timestamps on macOS:** `CAP_PROP_POS_MSEC` reads 0 (OpenCV 4.14) or −1 (5.1).
  - **Options:** (a) capture timestamps from AVFoundation directly (PyObjC, the sample buffer's presentation time; Mac only, and Windows needs its own check); (b) choose per frame between the locked delay and that delay ± one frame, keeping the lower reprojection (platform-independent, a workaround); (c) take load off the reader threads and measure whether the late stamps go away. Undecided.
- **Chosen: option (b), per-frame frame alias (2026-12-13, user: "willing to deal with temporary error for now").** For each camA frame the tracker tries camB at the locked delay and ± one frame interval and keeps the lowest reprojection (`alias` column in `track.csv`, `alias_share` in `report.json`). It adds about one frame of latency. Triangulation moved from `cg.triangulate` to a small DLT (`Stereo`), which gives the same result (within 0.2 mm on 800 live pairs) at 0.03 ms instead of 0.8 ms per point. The calibration-toss lock stays: it sets the base delay, and either of the two minima works.
  - **Offline on the 6 live takes:** rejected share 12–34% → 1–9%, reprojection p90 1.1–1.9 → 0.8–1.1 px, a_z −9.3 to −10.2. Accepted points +20–60%. Cost: the 3D track is a little rougher (residual to a local parabola, 9-point windows: median 0.23 → 0.32 mm, p90 up), because the recovered frames are noisier. The gravity takes (few late frames) are about unchanged. 30–55% of frames pick a non-zero alias; at low speed the choice is mostly noise and harmless.
  - **If this falls short at R8:** option (a), real capture timestamps.
- **Third live run (2026-12-13 17:54, `runs/20261213-175432`, `-175514-track3d-toss`): confirmed.** Locked at −3.5 ms after 163 moving frames (the takes' own best: −3.0 and −2.75 ms, covered by the alias choice). Tosses: rejected 6.0%, reprojection 0.40 / 1.05 px (median / p90), a_z −10.23. Hand bounce: rejected 3.7%, 0.49 / 1.11 px, a_z −10.00, 3D points on 43% of camA frames against 45–46% with the ball found in each camera. The slightly high a_z fits drag.
- **Next:** R8 (accuracy against a stand and against what the controller needs in sim).

### Bounce events, first version (R9, 2026-12-13): `spike/events.py`

`BounceEvents` is fed the tracker's accepted 3D points and emits one `impact` and one `apex` event per bounce, each committed once (no re-planning). `track3d.py` runs it live (third status line: period, drift, apex above impact), saves `events.jsonl` with each take and puts an `events` summary in `report.json` (replay too). Offline: `.venv-calib/bin/python spike/events.py runs/<track3d take> [-v]`.

- **Method (minimal):** a bounce is the lowest point after the ball has fallen 30 mm from the arc's top, confirmed when z climbs 10 mm back above it. Each arc gets a least-squares parabola per axis, gravity free, skipping points within 12 ms of the low point (contact). Impact time is where the falling and rising z-parabolas cross (as `ball_bounce.py`); impact position, `v_in`, `v_out` come from the fits. The apex event fires on the first point where the rising fit's v_z ≤ 0: apex time, height (desk z, and `h` above the impact), and the arc's horizontal velocity `v_xy`. Lateral drift per bounce = impact xy minus the previous impact's (`dxy`). A gap over 100 ms resets (lost ball).
- **Offline on the hand-bounce takes** (`-173151`, `-174708`, `-175514`): 36–63 bounces each, every impact with a usable falling arc but one. Period 0.32–0.34 s median (sd 21–25 ms); apex 13 cm above the hand (median; 3–22 cm); impact-to-impact drift ~45 mm median, arc sideways speed ~135 mm/s. Toss-only takes give no events, as they should.
- **Lag:** the impact event arrives ~58 ms after the impact (6 rising points after the 12 ms contact skip; 3D points are on ~45% of frames). The apex event arrives ~5 ms after the apex. Both are well before the next impact (~330 ms), which fits R13's one commitment per bounce, made after the apex. Lower `ARC_MIN` only if the controller needs the impact sooner.
- **Open, for R8: the frame alias warps every other arc.** On `-175514` the fitted gravity alternates −8.2 / −10.3 m/s² arc by arc (fit residual ~1 mm against ~0.3 mm). It's not the stamps (fitting against camA frame number gives the same) and not contact points (dropping the early points doesn't change it). Without the alias it goes away (g −9.2 to −10.3), but then 23–25% of points are rejected and half the arcs are lost. Neither "alias only when shift 0 fails the 3 px gate" nor "switch only if 2–3× better" helps (g sd stays ~1). Probably camB is off by a fraction of a frame on those arcs, which no whole-frame choice can fix. Effect on R9 (alias vs no alias, same bounces): apex height within ~1.5 mm (p90), but impact time differs by up to 6–9 ms and apex time by up to 8–11 ms (p90), median within 0.2–3 ms. R8 decides whether that matters; if it does, the fix is the earlier option (a), real capture timestamps.
- Floor-drop takes are not a check: the ball leaves the view near the floor, so their "impacts" are extrapolated across gaps.
- **Live run with events (2026-12-13 18:13, `runs/20261213-181355-track3d-bounce`):** 137 impacts and 130 apexes in ~57 s of hand bouncing; 1.8% rejected, 0.47 px; impact lag 58 ms, apex lag 4 ms; period 0.37 s, apex 16 cm above the hand. The arc-to-arc gravity alternation shows up live too (sd 0.9 m/s²).

### Video and side-by-side replay (2026-12-13)

- **Recording:** `track3d.py --video [scale]` saves `camA.avi`/`camB.avi` (MJPG gray, default 640×400, every frame) and `<cam>_t.npy` (capture stamps) with each take. A writer thread per camera does the encoding; capture only queues frames. First take with it (`runs/20261213-182421-track3d-bounce-video`, ~60 s, 270 MB): 0 frames dropped, 4.0% rejected, 0.23 px median: recording didn't hurt tracking.
- **`spike/render_take.py`:** an mp4 with camA over camB (ball circled, events on top) next to a MuJoCo view from camA's calibrated position. The tracked ball is orange; a white sim ball is re-launched at every impact with the measured v_out, gravity only. `--start/--dur` cut a stretch (`side_by_side_clean.mp4` = 18 clean bounces, 17.8–24.1 s).
- **`spike/replay_mujoco.py`:** the same replay in the interactive viewer, next to the arm (this script still loads the UR5e model; the lab arm is a UR10e, and `sim/` uses the UR10e). The desk frame is shifted so the median impact sits on the paddle face (the desk-to-robot transform is a lab measurement; `--origin`, `--yaw`). `--headless` prints sim minus real against time after impact.
- **Expected sim minus real at the apex:** calibration ~1–3 mm (mostly cancels, because the sim starts from the tracked impact), drag ~+5–8 mm (the sim has none), launch-velocity fit ±5–10 mm, warped arcs ~+12 mm.
- **Measured (whole take):** +12 mm in height, 5 mm sideways (median). But individual hand bounces are off by up to 250 mm, growing linearly with time, so the launch velocity is wrong. **Cause: the hand carries the ball** upward for 30–60 ms at a roughly steady 0.5–1.3 m/s before release, longer than the 12 ms `EDGE_S` skip, so the rising fit includes in-hand points and its v_out comes out too low (0.5–0.7 against ~1.7 m/s). This is a hand-bounce artifact; a paddle contact is ~1 ms (user, 2026-12-13: expects less carrying with a paddle; a retake with only clean bounces would test it).
- **Fix for replays: launch the sim at release.** Each apex event now carries `release` {t, p, v}: leading rising points more than 3 mm off a fixed-gravity (9.81) parabola are dropped (the hand still carrying), then the rest is fitted. With it, the gravity-only sim stays within 1.6 mm (median; 4.1 mm p90) of the real ball 200 ms after impact, against 24 mm (101 mm p90) launched from the impact's v_out. Over the 18-bounce clip at the apex: −0.1 mm in height, 0.4 mm sideways. On the fall the white ball ends up a few mm low: on clean arcs the gap grows smoothly from ~2 mm to ~6 mm by the next low point (drag; the drag-free sim falls faster), and doubles to ~12 mm on the warped arcs (tracking). An earlier −25 mm figure was a bug in `replay_mujoco.py`: it stepped a full 1 ms for each partial step, so the sim ran ~8% fast (fixed; the rendered videos were unaffected). The real falling arcs (stopping 60 ms before the hand) read −10.05 m/s², where drag predicts a little under 9.81: ~2% unexplained, possibly calibration scale or timing (worth ~3 mm here). The white ball's flight now ends at the next low point (the hand has the ball): `side_by_side_clean_release-launch_v2.mp4`. This is hindsight (known only at the apex), so it shows the real ball flies ballistically after release; it isn't a prediction. The controller's prediction question stays with R8.
- **Files in this take (keep all; the user will present it):** `side_by_side.mp4` (whole take, impact launch, as first rendered), `side_by_side_clean_impact-launch.mp4` and `side_by_side_clean_release-launch.mp4` (17.8–24.1 s, the two launch methods). `events.jsonl` was rebuilt from `track.csv` to add `release`; same events as live (summary values equal to µs/µm).

### Racket takes (2026-12-13 18:41–18:44)

- **Six takes with a pickleball racket instead of the hand/book,** all kept (user): `runs/20261213-1841*`–`1844*-track3d-paddle-video`, all with video, 0 frames dropped, 3–6% rejected. Lock +3.5 ms. 12–66 impacts per take; apex 17–24 cm above the racket (median, up to 53 cm), period 0.38–0.45 s.
- **Last take (`-184432`) rendered:** `side_by_side_release-launch.mp4` and `side_by_side_impact-launch.mp4`. Release launch: sim minus real at the apex +0.3 mm in height, 0.3 mm sideways (median), 2.2 mm p90. Replay: within ~1 mm up to the apex, −3.7 mm on the fall (drag).
- **The racket barely carries the ball** (user's expectation confirmed): the release search drops no points on 26 of 31 bounces.
- **But the impact event's v_out is noisy, carry or not:** it comes from a free-gravity parabola on the first ~6 rising points. Against the release-implied speed it is off by ±0.3–0.5 m/s (p10/p90), +0.2 m/s median on the racket, so an impact-launched sim misses the apex by +37 mm median. With gravity fixed at 9.81 on the same points, the error falls 3–4× (|err| p90 0.58 → 0.21 m/s racket, 0.54 → 0.21 hand; typical miss at 0.2 s 62 → 15 mm racket, 30 → 10 mm hand). **This is the shown failure that the minimal-first rule asks for before changing R7's "gravity left free":** candidate change for the impact fit (and the R8 predictor). **Applied 2026-12-13 (user):** `events.py` `fit_fixed_g` for the impact's rising arc (z parabola with g = 9.81, x/y lines); the apex event keeps its free fit (`g_fit`).
- **Second fix, same day: contacts hidden by the racket.** At some racket hits the ball isn't seen for ~70 ms around contact. The arc crossing was searched only within 30 ms of the last falling point, so it was missed and the impact fell back to that point (launch ~30 ms early, sim up to 190 mm high at the apex). `crossing()` now searches up to the first rising point and keeps the root where the falling arc goes down and the rising arc goes up. On `-184432` 3 hidden contacts are now found (1 still falls back); the hand take is unchanged.
- **Result on `-184432`, impact launch (`events_fixed.jsonl`, `side_by_side_impact-launch_allfixes.mp4`):** at the apex +5.1 mm in height, 1.9 mm sideways (median), 37 mm p90 (was +37 mm median, 180 mm p90). Replay: within ~1 mm up to 100 ms after impact, +3.5 to +5 mm after. This is the controller's situation (state known ~70 ms after impact), unlike the hindsight release launch.
- **Files kept as written** (user: keep everything): `events.jsonl` (live), `events_fixedg.jsonl` (gravity fix only), `events_fixed.jsonl` (both fixes); videos `side_by_side_release-launch.mp4`, `side_by_side_impact-launch.mp4` (before the fixes), `_impact-launch_fixedg.mp4`, `_impact-launch_allfixes.mp4`. Both scripts take `--events` and `--launch`.

### Reader/worker threads, retake (2026-12-13 18:54–18:58)

- **Change (user):** `cams.py` now has a reader thread per camera that only reads, stamps and queues, and a worker thread that does grayscale, rotation, detection and the video hook (option (c)). `track3d.py` gained a "redo calibration (r)" button: restarts the camB delay lock at any time.
- **Takes:** `runs/20261213-185459-track3d-paddle-worker` (before the lock, 7 s; deleted 2026-12-13 at the user's request), `-185725`, `-185823` (lock +2.5 ms, 0.32 px, contrast 4.3). Worker queue: 0 dropped.
- **Result: no improvement in the late stamps.** Frame intervals off by more than 2 ms: ~5% per camera (old threading 5–8%); arc-to-arc gravity sd ~0.9 m/s² (same); frames using a non-zero alias 52–65% (same). So the late stamps don't come from detection on the reader thread; they arise before `read()` returns. Remaining fix: option (a), AVFoundation capture timestamps. **Reverted (user: "whichever works more effectively", 2026-12-13).** Replayed at each take's best delay, new vs old threading: stamp jitter 4.9–5.5% vs 4.9–7.8%, frames using a non-zero alias 36–49% vs 42–50%, rejected 4.8 / 13.4% vs 2.6–6.3%, a_z and pairing the same. No measurable gain, so `cams.py` is back to one reader thread per camera. The redo-calibration button stays.
- Live rejections were higher (16–23%), but that was mostly the lock: replayed at each take's own best delay, `-185823` rejects 4.8% (`-185725` still 13%, not looked into). The best delay was −2.5 ms against the locked +2.5 ms, 5 ms apart, between the ±1-frame alias candidates.
- **Third events fix: the low point after a hidden contact.** When the ball vanishes while still falling (72–95 ms gaps) the first point after the gap can be the lowest, so the contact is *before* the low point, outside the search. `crossing()` now searches from the last falling point to the first rising point. All four rendered takes: 0 fallbacks; impact-launched sim at the apex |err| median 7–11 mm, p90 27–33 mm (was 100+ mm p90). `-185823`: `events_fixed.jsonl`, `side_by_side_impact-launch_allfixes_v2.mp4` (+8.8 mm height, 2.4 mm sideways median). The first render (`_allfixes.mp4`, live events) is kept.
- **Drag added to the sims (user, 2026-12-13):** `render_take.py` and `replay_mujoco.py` apply F = −½ρ Cd A |v| v to the white ball (Cd 0.47 default, `--drag-cd 0` off). On `-185823`, impact launch: height error by time after launch −1.2 / −1.8 / +0.1 / +0.4 mm (0–50, 50–100, 100–200, 200–300 ms), against +3.4 / +8.1 mm without drag. Drag stays out of the controller's predictor until R7's trigger (impact times consistently late).
- **Fix: the white ball vanished on some bounces** after the hidden-contact fix: a flight was ended by its own impact's low point (which can come after the contact). Now only a later impact's low point ends it.
- **Clean cut (user):** `side_by_side_clean_cut.mp4`, the four stretches where the ball is tracked through the whole flight (no gap > 30 ms outside ±60 ms of contact, normal period): 30 of 41 bounces, ~10 s of take (2.7–5.8, 7.2–8.8, 10.0–11.4, 33.4–37.8 s). Full take with drag: `side_by_side_full_drag.mp4`. Earlier renders kept.
- **The gaps at contact are not the racket hiding the ball (user, 2026-12-13): white markings on the racket face.** In the 25 gaps > 60 ms (0–16.5 s of `-185823`) the ball was detected in 68% of camA and 86% of camB frames, but 185 3D points there failed the 3 px reprojection check: the blobs were larger (r ~29 px against ~25 in flight) and less round (0.81 against 0.86), i.e. ball and marking merged, shifting the centre differently in each camera. Fix: cover the markings (matte black tape rather than marker, which can glint), retake the background. Same reason as R7's dark paddle face.
- **`ARC_GAP` 0.10 → 0.25 s:** those 104–168 ms gaps reset the events and lost whole stretches of bounces (11.35–14.24 s had none). With 0.25 s: 63 impacts instead of 42 on `-185823`, 0 fallbacks, accuracy unchanged on all four takes.
- **`side_by_side_0-16.5s.mp4` (user: first 16.5 s, everything, drag on, impact launch, `events_v3.jsonl`):** sim ball shown whenever the real ball is tracked except 2.60–2.67 s (before the first impact). At the apex +1.0 mm height, 1.7 mm sideways (median), 15.9 mm p90 (n 29).

### Taped racket, final takes (2026-12-13 19:15–19:17)

- **Racket markings taped matte black (user).** Takes `runs/20261213-191520`, `-191537`, `-191657-track3d-paddle-taped` (and `-191648`, 8.6 s, deleted at the user's request) (lock +1.0 ms). On the long takes rejected points near contact fell from 53% (untaped `-185823`) to 5–6%, contacts with a gap > 60 ms from 67% to 0–2%, typical gap at contact 67 → 16 ms; rejected overall 23% → 3.5%.
- **Final take `-191657`** (58 s, 122 impacts, bounced until rest): `side_by_side_final.mp4` (impact launch, drag Cd 0.47) and `side_by_side_final_release-launch.mp4`. Impact launch: at the apex +2.5 mm height, 2.4 mm sideways (median); replay −1.3 / −1.8 / +0.2 / +0.3 mm over 0–300 ms.
- **High bounces (30–60 cm above the racket, ~3 m/s) give the misses (p90 48 mm):** low bounces (apex < 6 cm above impact) 1.3 mm median, ≥ 6 cm 18 mm. Two causes: (1) 12 of 119 apexes leave the top of camB's view (camA's topmost ball 21–46 px from the frame edge), so there are no tracked points there (53 mm median); (2) in view, the impact launch speed (fixed-gravity fit on the first ~6 points, ~50 ms) carries a ~0.1–0.3 m/s error that grows to 60–100 mm over 0.3–0.4 s flights. For the controller: commit later with more points, or keep apexes at the planned 20–30 cm. For R8.
- **Release launch on `-191657`:** `side_by_side_final_release-launch.mp4`, at the apex −3.3 mm height, 0.4 mm sideways (median), 9.1 mm p90 (impact launch: 48 mm p90).
- **Why the impact launch misses on some bounces: the racket carries the ball (user's theory, confirmed).** On 52 of 107 in-view bounces the release search drops early rising points (the racket moving with the ball at contact, e.g. lowered to control the bounce). Those miss by 26.7 mm median at the apex against 8.0 mm for clean contacts; apex error vs impact launch-speed error: correlation 0.91. The robot's steady stroke shouldn't carry; if it does, commit to the state after release, not at first contact.
