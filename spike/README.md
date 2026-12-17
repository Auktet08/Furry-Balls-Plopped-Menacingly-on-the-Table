# Spike: cameras → ball → MuJoCo arm (2026-12-12)

Since 2026-12-17 the camera capture, the detector, the stereo tracker, the bounce events and the camera tools are in
the `bouncer` package (`bouncer/vision/`, `bouncer/tools/`; run them as `python -m bouncer <command>`). The scripts
left here import the package through `_path.py`; the dated sections below name the files as they were then.

A throwaway end-to-end slice, run before the plan's stages: two Arducams find a white ball, a rough stereo
estimate gives its 3D position, and a MuJoCo UR5e moves its paddle under it. It doesn't pass any plan gate
(no calibration, Mac instead of the Windows laptop, auto exposure, a sim arm without servoJ lag).

Run everything from the repo root, each in its own Terminal tab (Cmd+T), because each opens a window.

## Lab computer: cameras on native Windows (2026-12-16)

The cameras run from native Windows, not WSL (WSL sees no camera unless usbipd passes it through, which adds
delay). The Windows copy is `C:\Users\north\localdev\bouncer\Furry-Balls-Plopped-Menacingly-on-the-Table`,
with the WSL repo as its `wsl` remote. On Windows `.venv/bin/python` is `.venv\Scripts\python`, and `mjpython`
is plain `python`.

- `.venv` (Python 3.13, OpenCV 5.1 with GUI, MuJoCo 4.1.0) and `.venv-calib` (Python 3.12, aniposelib-pytorch,
  OpenCV 4.14) both have `cv2-enumerate-cameras`, which `find_arducams()` (bouncer/vision/camera.py) uses to find the two boards.
- One camera per USB controller (one each side of the laptop). Which board is camA is set by `CAM_KEYS` in
  bouncer/vision/camera.py, from the device paths `find_arducams()` prints; keep each camera in its port.
- `calib/`, `runs/` and `models/` are not on this machine: copy them from the Mac, or recalibrate.
- Camera latency: `python -m bouncer latency-check` (screen flashes, camera stamps), results in `CAMERAS.md`.
- Live loop (`bouncer live`, ghost, 500 Hz) on a synthetic drop replay, nothing else running: tick compute
  p50 0.74 ms, p99 1.7 ms (Mac 0.3 / 0.95), 17 of 10,000 ticks over 2 ms late, no points lost. Re-check with
  the cameras and tracker running.

| Step | Command | What to look for |
|---|---|---|
| 1. Both cameras | `.venv/bin/python -m bouncer cam-check` | Both images upright, ~120 fps each, camA on the left of the window, camB on the right (as you see them facing the cameras). Order and rotation are set in bouncer/vision/camera.py (`CAM_KEYS`, `ROTATE_180`); update the keys if a camera moves to another USB port |
| 2. Tune detection | `.venv/bin/python -m bouncer detect-tune` | Move the ball out of view and press `b`, then set the cutoff to ~40 so only the ball shows white in the mask. `q` saves |
| 3a. Sim, no cameras | `.venv/bin/mjpython spike/sim_follow.py --demo` | The paddle follows a fake ball moving in a figure-8 |
| 3b. Sim, waiting for cameras | `.venv/bin/mjpython spike/sim_follow.py` | Prints "waiting for ball data" until step 4 runs |
| 4. Stereo → sim | `.venv/bin/python spike/stereo.py --baseline 0.15` | Use your measured lens-to-lens distance in metres. Press `b` with the ball out of view, then move the ball slowly about 1 m in front of the cameras. `d` drops a sim ball onto the paddle |

Rig for tonight: tape both cameras to something stiff, side by side, level, facing the same way. A dark cloth
behind the ball, a bright lamp in front. Auto exposure stays on (OpenCV can't change it on macOS), so more
light means shorter exposures, less blur and a steadier 120 fps.

Mapping: a ball 1 m straight in front of the cameras lands 0.45 m in front of the sim robot and 0.55 m up.
Moving the ball right, up or closer to the cameras moves it the same way in the sim when you look from the
camera bar (the dark bar in the scene). Change where the bar stands with `--cam-pos x y z`.

Files: `cams.py` capture threads and timestamps, `detect.py` brightness detector (both now in bouncer/vision/),
`stereo.py` pairing by timestamp plus pinhole triangulation, `sim_follow.py` scene, IK and joint-speed limit.

## Can pick (2026-12-12, before the bounce sim)

The cameras find a stationary can, and a sim UR5e with a generic two-finger gripper picks it up at that spot.
The real arm carries a paddle, not a gripper; this only exercises cameras → 3D position → robot frame → IK.

| Step | Command | What to look for |
|---|---|---|
| A. Sim, no cameras | `.venv/bin/mjpython spike/sim_pick.py --demo` | The arm picks a can, holds it, puts it back, repeats |
| B. Sim, waiting for cameras | `.venv/bin/mjpython spike/sim_pick.py` | The can is assumed to stand on the floor, so the lens height doesn't matter. Add `--cam-pitch DEG` if the bar tilts down noticeably |
| C. Find the object | `.venv/bin/python spike/can_detect.py --ref-distance 1.0` | Put the object about 1 m away (rough is fine; that guess sets the scale). Press `b` with the object out of view, put it back, check that only the object is white in the masks (raise `cutoff` if the background shows). `p` picks, `r` resets. On `q` it prints the measured baseline and object size, and the flags to reuse them |
| D. Next runs | `can_detect.py --baseline B --obj-height H --obj-diameter D` and `sim_pick.py --obj-height H --obj-diameter D --obj-mass KG` | Use the printed values, or tomorrow's measured ones. The sim gripper widens to fit objects up to ~16 cm |

Check the numbers against a tape measure: Z is the distance from the bar to the can's axis, X is left/right of
the bar's centre (positive to the right, seen from behind the cameras). The sim always grasps the can because it
puts the sim can wherever the cameras say, so the tape check is the real accuracy test. "Z size" (from the can's
height in the image) is a second, independent depth estimate. Uncalibrated, expect several cm of error in Z.

The sim checks reach: it refuses a can closer than 0.25 m or farther than 0.80 m from the robot's base axis. The
robot base sits 1.45 m in front of the bar by default (`--cam-pos`), so a can about 0.65–1.2 m from the bar is
reachable.

## Path check demo (2026-12-14, side demo for the lab manager)

MuJoCo as a safety check. The task: pick the can, lift it (its bottom ~15 cm above the table), then carry it 25 cm
sideways along robot +y (`MOVE_DIST`, `--move-dist`): parallel to the camera bar, away from the robot. (Until
2026-12-14 04:40 the base turned 90° instead; changed so that obstacles stand beside the can as both cameras see
it, not one behind the other.) Every pose along that path is checked against the obstacles (`mj_geomDistance`,
≥ 2 cm clearance from every arm and gripper collision geom, and from the can while it is carried). Then the arm
runs it, or rejects it and stays home. Sim only, nothing moves the real arm. The object is a Red Bull can (it replaced
the Classico can at 05:00): the sim can has the size the detector measured (larger camera width × height); presets
use 5.9 × 17 cm, the can as the cameras measured it (not yet checked with a ruler). Headless runs save `plan.png`, `final.png`, `contact.png` (with
`--force`) and `report.json` to `runs/<time>-pathcheck-<scene>/`. The images look from the cameras' side, so the
move runs left to right.

| Command | What to look for |
|---|---|
| `.venv/bin/python spike/path_check.py --compare` | `compare.png`: can only, green path, ACCEPTED, beside the blocked scene, red path, REJECTED. The one image to send |
| `... --scene clear --headless` | ACCEPTED, can picked, carried 25 cm and still held |
| `... --scene nearby --headless` | Two boxes 20 cm off the can's line of travel: still ACCEPTED, min clearance 9.8 cm. The check doesn't reject just because something is there |
| `... --scene shallow --headless` | A 4 cm book beside the can, in the way: ACCEPTED, min clearance 7.0 cm. The can is carried over it |
| `... --scene blocked --headless` | A 20 cm bottle 9 cm beside the can: REJECTED, "the carried can would hit bottle at 44% of '25 cm sideways move'", arm stays home |
| `... --scene blocked --force --headless` | Runs it anyway: the carried can hits the bottle |
| `.venv/bin/mjpython spike/path_check.py --scene blocked` | Live viewer, path drawn in the scene, for your own screenshots |
| `... --obstacle X Y SX SY H` | Add your own box (robot frame, m), repeatable |

### Scene detection (cameras): clicks + SAM 2, per object

`spike/scene_detect.py` (needs `ultralytics` in `.venv` and `models/sam2_t.pt`; `--sam sam2_s.pt` for the larger
model). On `s` both frames freeze in a click window: click the **can first** in camA (left) and camB (right), `n`,
then each obstacle the same way (right click = not this, `u` undo, SPACE send, ESC cancel). Each click runs SAM 2
on that camera (about 0.3 s), giving one mask per object per camera: no shadows, no label holes, and an object half
hidden behind another is still its own mask. Then for each object on its own: an occupancy grid from its two masks
only gives its position (centre) and height, and its mask width in each camera gives its size; obstacles are sent as
squares of side max(width A, width B). Why: a grid built from all masks together stretched an 8 cm can to
10 × 15–17 cm along the sight lines (even with perfect masks) and merged objects one behind the other, so the
distances between objects came out wrong. The robot stands beside the scene, 0.5 m from the iPad centre; the map
panel shows it, its reach, the can's move (red band) and the footprints last sent.

The live view still shows the background-difference masks and the shared grid (`b`, `n`, `f`, trackbars), only as a
preview of where things are; sending doesn't need a background.

Demo scenario: can alone, `s` (accepted); add a shallow object (≲ 5 cm, e.g. a book) beside the can on the red band,
`s` (accepted, carried over it, clearance shown); swap it for a tall one (≳ 13 cm), `s` (rejected). "Beside" = to
the right of the can as seen from behind the cameras (towards camA's side): the can moves to the right in both
images. Keep the gap at least ~6 cm, or the fingers on the way down can be what hits.

| Step | Command | What to look for |
|---|---|---|
| 1. Checker | `.venv/bin/python spike/path_check.py --listen` | "waiting for a scene" window and the 3D sim |
| 2. Detector | `.venv/bin/python spike/scene_detect.py --calib calib/20261214-041644` | "SAM 2 ... ready"; map panel: cameras, robot (blue dot), reach rings 0.25–0.80 m |
| 3. Can | Can alone near the iPad centre, `s`, click it in both views, SPACE | Terminal: can position, widths, height. Checker: ACCEPTED, picked and carried |
| 4. Obstacles | Add them, `s`, click the can, `n`, each obstacle, SPACE | Terminal: centre and edge distances between objects. Checker: verdict |
| 5. Replay | `path_check.py --scene-file runs/<time>-scene/scene.json` (`--headless`, `--force`) | Same scene in the viewer, or run anyway |

**Stacking (05:10):** an object standing on another (a can on the book) works: click each one separately. Its own
grid may start above the table; its box is sent resting on the one below (from that one's top to its own top).
Simulated: a 8.6 × 11 cm can on a 4 cm book next to the Red Bull, rejected on the sideways move.

Every `s` (unless cancelled) saves `runs/<time>-scene/`: `clicks.png` (the click window with the masks),
`obj<k>_cam?.png` (each object's masks; obj0 = can), `detect.json` (clicks, each object's position, widths, size,
height), `scene.json` (if sent), and the preview's frames, masks and height map as before.

Offline check (2026-12-14, saved frames of the 04:23–04:26 sends, points placed by hand): Red Bull can widths 5.6–5.9
cm in both cameras, Bush's stack 8.5/8.6 cm; edges 10.7 and 10.9 cm apart where the shared grid had them touching.

## Ball tests (2026-12-12 evening, Mac)

`ball_bounce.py` records takes of a real ball bouncing and prints restitution, bounce period, tracking through
impact and a scale check. Every number is a ratio inside one camera's image or a time, so it needs no
calibration or baseline. With `--baseline B` it also fits g from the stereo track, which checks the baseline.
Each take is saved under `runs/<time>-<label><n>/` (`report.json` plus raw per-camera detections).

| Test | Command | Do this |
|---|---|---|
| 0. Detector | `.venv/bin/python -m bouncer detect-tune` | Ball out of view, `b`, cutoff ~40, check that only the ball is white. `q` saves |
| 1. Drop on table | `.venv/bin/python spike/ball_bounce.py --label drop` | Table edge ~1-1.5 m from the bar, dark cloth behind. `b` with no ball, space, drop from ~30 cm, let it bounce out, space. Repeat 3-5 times |
| 2. Drop on paddle | `... --label paddle` | Paddle flat on the table, rubber side up, same drops. Restitution of the paddle (R11 preview) |
| 3. Hand bounce | `... --label hand` | Bounce the ball on a hand-held paddle for ~10 s at a steady ~25 cm. Period and its spread = the rhythm a stroke must hold (R12) |
| 4. Scale check | add `--baseline B` (tape-measured, m) to any test | `g fit` should be ~9.8. If not, the printed baseline is what the stereo track implies |

Read the report: `e_time`, `e_height` and `e_speed` should agree within a few %; `Z_g / Z_size` near 1.0
means the focal length and timestamps are sane; "tracking within ±20 ms of impact" below ~70% means the
tracker loses the ball at contact (R7); roundness falling a lot at speed means motion blur (more light).
