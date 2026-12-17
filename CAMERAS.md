# CAMERAS.md: Arducam B0332 reference

This is the fixed reference on the cameras for the UR10e ping-pong bouncer project (the lab arm is a UR10e, user 2026-12-14; the repository and plan file names still say `ur5e`). The project uses two Arducam B0332 cameras, world-fixed on one rigid stereo bar beside the arm.

- **What this file is:** facts about the B0332 from Arducam's published sources, derived numbers labeled as derived, and the values still to measure. It is the camera counterpart of `ARM.md`.
- **What it is not:** a plan. Mounting, sequencing and gates are in `docs/plans/2026-12-12-1722-feat-ur5e-bouncer-home-to-lab-plan.md`.
- **Verified:** 2026-12-12 against the Arducam B0332 datasheet and product listings. Not yet checked against the cameras themselves; §4 lists what to measure.

---

## 1. Sources

| Key | Source | Contents |
|---|---|---|
| DSC | B0332 datasheet, https://www.welectron.com/mediafiles/productimg/arducam/Amazon/B0332_OV9281_Global_Shutter_UVC_Camera_Datasheet.pdf | Technical parameters, dimensions, UVC controls |
| AP | Arducam product page, https://www.arducam.com/?p=71888 | Product summary, price |
| WL | Welectron listing, https://www.welectron.com/Arducam-B0332-120fps-Global-Shutter-USB-Camera-Board | Arducam's product text: frame-rate table, trigger support, dimensions |

Arducam's external-trigger guide was linked from WL (`arducam.com/docs/uvc-camera-module/.../external-trigger-snapshot-mode/`) but returned 404 on 2026-12-12. Find the current page at https://docs.arducam.com before relying on trigger mode.

---

## 2. Specifications

| Property | Value | Source |
|---|---|---|
| Sensor | OmniVision OV9281, 1/4", monochrome, global shutter | DSC; WL |
| Resolution | 1 MP, 1280 × 800 | DSC |
| Pixel size | 3 µm × 3 µm | DSC |
| Dynamic range | 68 dB | DSC |
| Interface | USB 2.0, UVC; native UVC drivers on Windows, Linux and macOS | DSC; WL |
| Data formats | MJPG, YUY2 | DSC |
| Frame rates, MJPG | 120 fps at 1280×800, 1280×720, 800×600, 640×480, 320×240. **Conflict:** the same table also lists 100 fps at 1280×800, 800×600, 640×480, 320×240 | DSC; WL |
| Frame rates, MJPG, low res | 210 fps at 640×400 and 320×240 | WL |
| Frame rates, YUY2 (uncompressed) | 10 fps at 1280×800 and 1280×720 | DSC; WL |
| Lens | M12 mount (M12 × P0.5), EFL 2.8 mm, 70° horizontal FOV, distortion < 1% | DSC |
| IR | No IR filter; sensitive to IR | DSC; WL |
| UVC controls | Contrast, saturation, exposure, white balance; auto exposure and auto white balance | DSC; WL |
| External trigger | Reserved trigger ports; "support trigger via external signal" (snapshot mode) | WL |
| Power | 5 V DC, 200 mA max | DSC |
| Board size | 38 × 38 mm; hole pitch also fits 34 × 34 and 28 × 28 mm | DSC; WL |
| Cable | 1 m default; 2, 3 and 5 m optional; ZHR-4 connector on the board | DSC |
| Operating temperature | −20 to +70 °C | DSC |
| Price | $49.99 (Arducam store) | AP |

---

## 3. Derived numbers (pinhole approximation; confirm with calibration)

- **Field of view:** 1280 px × 3 µm = 3.84 mm sensor width. With a 2.8 mm EFL that gives about 69° horizontal, matching the quoted 70°. The 800 px height gives 2.4 mm and about 46° vertical.
- **Coverage at 1 m:** about 1.37 m wide and 0.86 m tall. That is about 1.07 mm per pixel at 1280 × 800.
- **Ball size in the image:** a 40 mm ball at 1 m spans about 37 px at 1280 × 800. If 640 × 400 is binned (full FOV), it spans about 19 px. If it is cropped, the FOV shrinks instead. Which one applies is unknown (§4).
- **Motion blur:** a ball dropped from 30 cm hits the paddle at about 2.4 m/s and moves 2.4 mm per millisecond of exposure. A 2 ms exposure keeps blur under 5 mm, about 4–5 px at 1 m.
- **Frame interval:** 8.3 ms at 120 fps, 10 ms at 100 fps, 4.8 ms at 210 fps. Two free-running cameras can be up to one frame interval apart. At 2.4 m/s, a 4 ms offset is about 10 mm of ball travel, so the fusion has to use per-frame timestamps.

---

## 4. Unknowns to measure (fill in as results arrive)

| Item | Value | Notes |
|---|---|---|
| Both cameras enumerate and stream together on the Windows laptop | **Windows (OMEN 16, 2026-12-16): yes**, one camera on each of the laptop's two AMD USB controllers, DirectShow, 1280×800 MJPG: about 101–112 fps each, median interval 9.0–9.7 ms, longest gap 13–27 ms, 0–4 late frames per 2 s. MJPG must be set *after* size and fps on DirectShow (set first it falls back to YUY2, 11 fps). Media Foundation repeats frames: ~112 reads/s but only 60 unique, gaps to 73 ms, and takes ~20 s to open, so it is not used. One camera alone measured 113–120 fps; why two run ~10% short of 120 (not USB, not duplicates, not battery) is open. **On the MacBook (2026-12-12): yes**, both through one Anker USB-C hub (shared USB 2.0 link), each about 117–121 fps at 1280×800 alone and together, a few late frames (max interval 18–32 ms). **800×600 MJPG at 2 ms (2026-12-17, `bouncer cam-check --headless`): 120.4–121.2 fps each, longest gap 16–17 ms, no repeated frames**; the ~10% shortfall seen at 1280×800 does not appear in this mode | Plan R1, step 1 |
| Achieved fps and frame-interval jitter, 1280×800 MJPG | Mac, rough: 120 fps, median interval 8.0–8.1 ms. Jitter not yet measured properly | Settles the 120 vs 100 fps conflict: **120 fps**, at least on macOS |
| Achieved fps, 640×400 MJPG | _?_ | Is 640×400 binned (full FOV) or cropped? |
| Dropped frames with both cameras running | Windows, separate controllers: no repeated frames, a few late ones (see the Windows row above). **800×600 at 2 ms (2026-12-17): none dropped or repeated in 12 s**: every stamp fits the frame clock with no one-frame step (timestamp row below). Mac, one hub: 4.1% late, longest gap 55 ms | Same USB controller vs separate controllers |
| MJPG decode time per frame on the laptop | _?_ | |
| Glass-to-glass latency (event to decoded frame) | **Windows (2026-12-16), `spike/latency_check.py`, now `bouncer latency-check`** (laptop screen flashes, both cameras, flash call to frame stamp; the 144 Hz screen adds an estimated ~10-15 ms, taken off as 12 below). 2 ms exposure, 3 interleaved rounds of 15 s per mode: **1280×800 ~60 ms** (71.7 ± 3.6 with screen), **800×600 ~43 ms** (54.9 ± 5.7), **640×480 ~41 ms** (53.4 ± 4.9), **320×240 ~35 ms** (46.9 ± 5.9). The default since then, 800×600 at 2 ms, measured again: ~52.5 ms with screen, **~40 ms**. Auto exposure at 1280×800 was ~72-77 with screen, and Media Foundation no faster than DirectShow (76-77), so the delay is in the camera and its USB link, not Windows' capture code. Repeats of one setting differ by up to ~16 ms, so compare means of interleaved runs. WSL is not involved: the cameras are attached to Windows only. Published UVC figures are ~40-100 ms | Chooses the mode (`cams.py` WIDTH/HEIGHT); feeds sim camera.latency and live_send --stamp-latency-ms |
| Timing offset between the two cameras, free-running | _?_ on Windows. **Mac (2026-12-13), from 91 floor impacts timed in both cameras: left − right = +0.3 ms median, 1.1 ms standard deviation**, no drift within a take. This is the difference in pipeline delay, not the exposure phase, which the per-frame timestamps absorb | Decides whether hardware sync is needed (plan R4) |
| Frame timestamp source on Windows (driver sample time vs arrival time) | **Arrival time, and Windows hands the frames over on a 16 ms tick (2026-12-17).** OpenCV's DirectShow backend gives no sample time (`CAP_PROP_POS_MSEC` reads −1, `grab()` returns at once), so each frame is stamped when `read()` returns. The frames come on a 16 ms (62.5 Hz) tick, usually two at a time about 4 ms apart, so the gaps alternate ~4 and ~12 ms, with a lone ~16 ms gap 4–5 times a second. Against the frame clock (stamp fitted against frame count over 12 s: camA 120.625 fps, camB 120.623, no drops) each stamp is 0–12 ms late, standard deviation 2.9–3.1 ms: a 4.4 Hz sawtooth (twice 62.5 Hz beating against 120.6 fps) with a ±2 ms alternation on top. Plain OpenCV on one camera shows the same, and Windows' 1 ms timer (`timeBeginPeriod(1)`) does not change it, so it is not the tracker's code nor the system timer; most likely the USB video driver's transfer size (16 ms is 128 USB microframes). The frame clocks are steady, so stamping each frame on the fitted period (at the least-delayed arrivals) should remove most of it | The sim stamps frames with ±1 ms of white jitter (`camera.jitter`). White jitter of the same size (±4 ms) passes 140/200 against 141 (`results/20261217-075042-camstamp-jitter4ms`), but the sim has no correlated stamp error, so the sawtooth's effect is not known. The tracker's camB interpolation sees it too |
| Minimum manual exposure; are exposure units absolute? | _?_ | Target ≤ 2 ms if needed (plan R3: add when auto exposure fails) |
| Auto exposure, gain and white balance can be disabled and stay off | _?_ | Hexa-Bouncer saw UVC reads return defaults, not the set values |
| Intrinsics and distortion per camera | **Calibrated 2026-12-13**, `calib/20261213-161233/calibration.toml` (iPad ChArUco, 73 pairs, 1280×800, rotated 180°). camA: fx 920.3, fy 920.6, cx 643.1, cy 401.2 px. camB: fx 915.9, fy 915.8, cx 643.4, cy 409.1 px. Both fit best as pinhole with no distortion terms (aniposelib picked it on held-out views; k1k2 was no better). fx is within 2% of the 933 px the 2.8 mm / 3 µm spec gives. Bundle adjustment 0.13 px median, 0.31 px p90. Baseline 792.3 mm (tape: 790 mm). Gravity from triangulated drops: 10.15 m/s² median | From calibration (plan R5) |
| Trigger-mode wiring, voltage and achievable fps | _?_ | Only if plan R4's condition is met |

**First results on the MacBook Pro (M2 Pro), 2026-12-12.** These come from the Mac, not the Windows laptop, so they don't settle the rows above. They show what to expect.

- **Modes offered on macOS:** 1280×800 at 120 or 100 fps (MJPG), 1280×800 and 1280×720 at 10 fps (uncompressed), and 120/100 fps at 1280×720, 800×600, 640×480 and 320×240. **There is no 640×400 at 210 fps mode.** Check whether Windows offers it.
- **Both cameras on one USB 2.0 hub port (Anker USB-C hub):** they streamed together at 1280×800/120, about 121 fps each over 5 s (ffmpeg), and about 119–122 fps each through OpenCV.
  - Over 4 s through OpenCV, 5–29 frames per 2 s arrived late (more than 1.5 frame intervals after the previous one).
  - Apart from startup, the longest gap was 63 ms, in a dim room with auto exposure on.
- **Both cameras report the same serial number (UC762).** Tell them apart by USB port (macOS unique ID 0x14… vs 0x11…), and keep each camera in the same port.
- **No manual exposure through OpenCV on macOS** (`CAP_PROP_EXPOSURE` reads −1). Set exposure on Windows (MSMF/DirectShow) or with a UVC tool.
- **Detection by brightness costs about 0.5 ms per 1280×800 frame** on the Mac (`spike/detect.py`, now bouncer/vision/detector.py).

**Ball tests on the MacBook, 2026-12-13** (47 takes, 94k frames per-camera total, both cameras on the hub, auto exposure; details in the plan's "Ball tests" results):
- **Frame timing:** 119.4–120.8 fps, median interval 8.0 ms, **4.1% of frames late** (more than 1.5 intervals), longest gap 55 ms, typical longest gap per take ~20 ms.
- **Blur under auto exposure:** roundness drops from ~0.85–0.92 (slow) to ~0.75–0.85 (fastest frames, up to ~4 m/s). The ball stays detectable.
- **Ball lost at contact with a bright surface in view:** 3–4 frames (25–35 ms) per contact with a hand-held book, as ball and book merge into one blob. Not seen against the floor, which is part of the background.
- **Gravity vs ball-size depth disagree by ~1.2–1.4×** in every take, at 0.5–1 m. Focal length cancels out of that ratio, so the cause is the measured radius or non-square pixels. Recheck after calibration (R5).

---

## 5. Facts that shape the project

- **Monochrome.** Hexa-Bouncer's orange BGR colour gate does not apply. Detection uses brightness: a white ball against a dark backdrop, under lights the rig brings.
- **High frame rates are MJPG only.** Uncompressed YUY2 runs at 10 fps, so every useful mode is JPEG-compressed and has to be decoded on the laptop. Decode time and compression artifacts belong in the latency and accuracy budgets.
- **USB 2.0 and bandwidth.** Hexa-Bouncer could not stream two 120 fps cameras over one USB 3.0 bus and fixed it with a second controller. It also saw recurring 70 ms acquisition stalls (`~/localdev/Hexa-Bouncer`, `TODO.cs:127-160`). Test both cameras together before assuming they share a controller.
- **No IR filter.** Visible lights work, and so would 850 nm IR illumination. IR is an option if visible lighting is a problem in the lab.
- **The M12 lens is swappable.** A narrower lens would raise pixels per ball if 70° proves too wide for the bounce zone.
- **Cable length.** The 1 m default cable sets how far the laptop can sit from the bar. Longer cables are a purchase decision.

---

## 6. Rig notes (2026-12-12, MacBook spike)

- **Mounted on the bar, both boards upside down.** `spike/cams.py` rotates every frame 180° (`ROTATE_180`).
- **Cameras by USB port.** Both boards report the same serial (UC762), so macOS tells them apart only by a unique ID built from the USB port. camA = `0x1100000c456366`, camB = `0x1400000c456366` (`CAM_A_UID`, `CAM_B_UID` in `spike/cams.py`). Moving a camera to another port changes its ID.
- **Names and sides (2026-12-13, user): camA and camB.** Facing the cameras, camA is on the left; seen from behind the bar, camB is on the left and camA on the right. Hand test in `cam_check` confirmed it: covering camB darkened the camB panel. The calibration agrees: camB is ~792 mm from camA, to camA's image-left, with the cameras toed in ~41°. camA is OpenCV index 0 and the left panel in every viewer. These names replace cam0/cam1, "index 0/1" and LEFT_UID/RIGHT_UID; an earlier note here had the sides backwards (left/right was read from both sides, and the index order came from ffmpeg, which is unstable). Set in `cams.NAMES`; label the cameras physically A and B.
**Capture mode chosen 2026-12-16: 800×600 MJPG, 2 ms exposure** (bouncer/vision/camera.py, then `spike/cams.py`). In the sim with each mode's measured
latency, frame rate and noise scaled by pixels per degree (1.09 mm at 1280×800): 800×600 passes 113/200 drops,
1280×800 85, 640×480 64, 320×240 0 (`results/20261216-220220-camera-mode-choice`). Lower modes lose more to
noise than they gain in latency. The 4:3 modes crop the sides (about 58° wide instead of 69°) and keep the full
sensor height, so the nominal focal length is 933 × height/800 px (`cams.F_PX`, 700 px at 800×600). On DirectShow
a 1280×720 request returns 640×480. At 800×600 both cameras average ~121 fps but arrive unevenly: median interval
10.4 ms against a mean of 8.3, 6-8 late per 2 s (Windows hands the frames over in pairs on a 16 ms tick: the
timestamp row in §4). Exposure in DirectShow units is log2(seconds): −9 ≈ 2 ms,
−10 ≈ 1 ms; −7 and longer clip at the ~8 ms a 120 fps frame allows, where auto exposure sat indoors. A camera
sometimes opens on Windows with no mode (−1×−1) and no frames (about 1 open in 5 when reopened quickly);
The camera module now waits 3 s for a first frame and reopens, up to 3 times. On 2026-12-17 camB needed the third
try in 1 of 5 opens of the pair.

- **Re-arranged 2026-12-14 (user), for the path-check demo.** Tape between the lenses: 28 in (711 mm), down from 790 mm. The cameras are angled (toed in), not parallel. The 2026-12-13 calibration (`calib/20261213-161233`) no longer applies; a full new calibration (all steps of `docs/plans/anipose-setup.md`, floor pair included) replaces it. Its Step 4 baseline should come out near 711 mm. The boards are now mounted upright, so `cams.ROTATE_180` is `False` from 2026-12-14 on. Calibrations and takes from before then were recorded rotated. Same USB ports, so camA/camB are unchanged (user checked in `cam_check`). **New calibration (2026-12-14): `calib/20261214-024922`**: 66/66 pairs, verdict ok, board reprojection 0.12 px, baseline 701.2 mm (tape 28 in, 711 mm, read to the nearest inch). camA fx 921.4, cx 640.8, cy 402.4 px; camB fx 914.4, cx 637.1, cy 390.2 px. Desk frame from its floor pair: 13/15 corners, floor residual 0.35 mm; camA at (0.43, −0.56, 0.20) m and camB at (−0.26, −0.65, 0.28) m from the iPad centre. ~~Use this calibration for the path-check demo.~~ **Superseded the same day by `calib/20261214-041644` (04:16):** the bar shifted against the table after 02:49 (user, certain; the table is level). 60/60 pairs, verdict ok, board reprojection 0.10 px, baseline 700.6 mm. camA fx 918.3, cx 641.4, cy 400.4 px; camB fx 912.7, cx 636.6, cy 391.3 px. The two cameras kept their relative pose (camA→camB rotation 51.75° vs 51.83°, offset within 4 mm), but the floor plane in camA's frame moved about 6°. Desk frame: camA 13 / camB 15 floor corners, floor residual 0.68 mm; camA at (0.36, −0.61, 0.27) m and camB at (−0.34, −0.68, 0.28) m from the iPad centre. Use this calibration for the path-check demo.
- **Focus differs between the cameras.** With both cameras on the same target, index 0 (left seen from behind the bar) scored about 31 on a sharpness measure (Laplacian variance) and index 1 (right seen from behind) about 8.5. The original note called index 0 "right", probably as seen facing the cameras. The target was probably closer than the lens's rated 1 m minimum focus distance. The user had decided not to turn either lens. **2026-12-13:** the first iPad calibration session (`calib/20261213-155944`, 63 pairs) failed because camB decoded almost no ArUco markers: 4 of 63 images had any ChArUco corners, against 41 for camA, and its images were 3–4× less sharp (Laplacian variance 69 vs 295, 133 vs 459 on the same pairs). Flipping the images didn't help, so it isn't mirroring. Neither lens was touched before the second session. camB gets refocused only if the live marker count shows it can't read the board. The next session (`calib/20261213-161233`) uses a live per-camera marker count in the recorder to keep camB's poses readable. Recheck at 1–1.5 m before calibration (plan R5), because a lens turned after calibration invalidates it.
- **Lens facts:** M12 × P0.5 threaded mount (DSC); focus range 1 m to infinity (WL). Arducam's Raspberry Pi camera docs say they glue M12 lens threads at the factory and advise brief heat before turning (https://docs.arducam.com/Raspberry-Pi-Camera/Native-camera/Troubleshooting/, §19). Not confirmed for the B0332. Whether it has a set screw or lock ring is also unconfirmed.
- **A stuck capture blocks a camera.** One camera fell to about 1 fps with poor images while an earlier ffmpeg capture was still running. Close other capture programs before measuring.
- **The frames may come back smaller than requested.** One macOS run delivered 1280×720 on one camera instead of 1280×800. `spike/stereo.py` assumes 1280×800, so check the delivered size before triangulating.
- **Camera order bug, fixed 2026-12-13.** `find_arducams` took OpenCV indexes from ffmpeg's device list, but ffmpeg's order of the two Arducams changes between calls, while OpenCV's stays fixed (index 0 = `0x1100000c456366`, index 1 = `0x1400000c456366`, matched by grabbing frames from ffmpeg by ID). OpenCV's macOS backend appears to sort devices by unique ID, so `find_arducams` now uses each ID's rank in the sorted ID list. Any run before the fix may have left/right swapped: the calibration session `calib/20261213-161233` was in the right order, the ball takes `runs/20261213-1627*`/`1628*-gravity*` were swapped. A stereo reprojection error of tens of px is the sign.
- **Camera check, 2026-12-17 (Windows laptop, the refactored package).** `CAM_KEYS` found both boards (DirectShow indexes 1 and 2; index 0 is the laptop's webcam). 800×600 MJPG, exposure −9 (2 ms), mean brightness 92 (camA) and 103 (camB) of 255 under the room lights. The cameras were not on the bar: camA faced the workbench past a chair, camB the poster wall, rolled about 12°. No calibration session is on the laptop or in the WSL copy, so 3D tracking was not tried; `track --headless` ran 20 s with a stand-in calibration (nominal intrinsics, cameras 150 mm apart) to check that it starts and stops. Frame timing and stamps: the rows in §4. WSL sees no camera, so everything ran in the Windows venvs on the WSL checkout, from the repository root: `/mnt/c/Users/north/localdev/bouncer/Furry-Balls-Plopped-Menacingly-on-the-Table/.venv/Scripts/python.exe -B -m bouncer cam-check --headless 10` (`.venv-calib` for `track`, which needs aniposelib; `-B` keeps Windows bytecode out of the WSL tree).
