---
title: Refactor to industry-standard structure (no ROS 2) - Plan
type: refactor
date: 2026-12-17
branch: refactor/industry-standard (from refactor/arch-combined at f13af77)
execution: code
---

# Refactor to industry-standard structure - Plan

## Goal

The user asked (2026-12-16, overnight) for the codebase to be brought in line with industry standards, evaluated
critically first, on its own branch. A pasted design note proposed ROS 2 on Windows for the stereo perception. The
evaluation (`docs/adr/0001-ros2-evaluation.md`) recommends against ROS 2 for now and for its patterns in plain
Python. This plan is the refactor that follows from it.

## Constraints

- **Behaviour of the control code is unchanged.** Every module of the control loop keeps its boundaries and the
  single-writer state rule. Acceptance: all unit tests pass and the standard 200 drops give the same result per drop
  before and after (141/200 at the defaults, `runs.json` identical apart from timing).
- **The first lab work on the real Lite 6 is close.** Nothing here is merged; `refactor/arch-combined` stays the
  branch the lab bring-up was tested on. Each behaviour change is its own commit with its own tests, so it can be
  taken or left on its own.
- **Results stay.** The result folders are the evidence behind every default; they move with the code, unedited.
- **No hardware here:** cameras and the arm are not on this machine. Hardware paths are tested with fakes and
  recorded or synthetic data; what could only be checked on hardware is listed at the end.

## Findings that drive the work (from reading the code, 2026-12-16)

1. **Production code lives in `spike/` and is loaded by file path.** `sim/live_send.py` loads `spike/track3d.py`
   with `importlib`, swaps its `Tracker3D` class for a subclass and runs its `main()` with a rewritten `sys.argv`.
   `sim/r8_real.py` and a test load spike files the same way. `sim/lite6_check.py` imports its fake arm from
   `sim/tests/`.
2. **The stereo tracker runs on the window loop.** `track3d.live` drains both cameras' detections, pairs and
   triangulates them inside the OpenCV loop, behind `cv2.waitKey(5)` and the drawing of both views. Every point the
   control process gets waits for that loop: at least 2.5 ms on average, 5 ms and the drawing time at worst, plus
   the delay-lock search (a whole delay curve through aniposelib) every 0.5 s until the lock.
3. **The inter-process clock contract no longer holds.** `ball_link.py`, `live_send.py`, `realtime.py`, `sim/README.md`
   and `docs/lab-bringup-lite6.md` say both processes run in WSL2 and share `perf_counter`. Since 2026-12-16 the
   cameras run on native Windows. A vision process on Windows and a control process in WSL2 have different
   `perf_counter` epochs (QPC since host boot against CLOCK_MONOTONIC since VM boot): the predictor would fit arcs
   to stamps seconds to hours away from its own clock. (UDP to 127.0.0.1 from Windows reaches WSL2 only in mirrored
   networking mode, so whether this bites depends on the WSL configuration.)
4. **Stale points at start-up.** The control process binds its UDP port before the arm's slow start move (up to
   tens of seconds) and drains whatever queued up on its first tick; the watchdog counts arrival time, so a burst of
   old points looks like a live ball.
5. **No packaging.** No `pyproject.toml`; dependencies are a line in the README; `sim/` holds the real-arm backend,
   the control loop and the vision sender, not just the simulator; tests live inside the package; generated results
   live inside the package directory.
6. **Settings spread out on the vision side:** `cams.py` constants, `spike/detect_params.json` (written next to the
   code), `track3d.py` constants, `live_send.py` flags.
7. **No lint, no CI.** Library modules print instead of logging.
8. **The camera-mode choice used the glass-to-stamp latency alone** (`results/20261216-220220-camera-mode-choice`:
   800x600 at 43 ms). The live path adds the tracker's pairing wait (~1.5 camB frames, 12-16 ms) before a point can
   leave the vision process. U0 measures what that does to the expected pass rate.

## Work units (in order; each one a commit that passes the tests)

- **U0 Evidence.** Re-run the camera-mode comparison with the pairing wait added to each mode's latency
  (`results/<stamp>-vision-pipeline-latency`). Baseline the 200 drops on the untouched code.
- **U1 Plan and architecture.** This file, `docs/adr/0001-ros2-evaluation.md`, `docs/architecture.md`.
- **U2 Ball link version 2** (on the old layout, so it can be cherry-picked onto `refactor/arch-combined` for the lab):
  the packet carries the send time as well as the capture time, both on the sender's clock; the receiver keeps the
  minimum of (arrival - send) over a sliding window as the clock offset and moves every capture stamp onto its own
  clock. Points older than `max_age_s` are dropped and counted. The control process discards the backlog that queued
  during the start move. `--host` / `--bind` for a WSL2 control process in NAT mode. Tests with two clocks hours
  apart over a real socket.
- **U3 Package.** `sim/` becomes `bouncer/` with `control/`, `robot/`, `vision/`, `sim/`, `tools/` subpackages
  (`git mv`, history kept); `tests/` and `results/` move to the top level; the fake xArm moves into the package
  (production code uses it for `lite6_check --fake`); `pyproject.toml` (dependencies and extras, pytest and ruff
  settings, a `bouncer` console script); `python -m bouncer <command>` for every tool. Acceptance: tests pass, the
  200 drops identical, every CLI's `--help` runs.
- **U4 Vision into the package.** `spike/cams.py`, `detect.py`, `events.py`, the tracker classes of `track3d.py`,
  `cam_check.py` and `latency_check.py` move into `bouncer/vision/` and `bouncer/tools/`; no more loading by path
  or class swapping. The remaining spike scripts import the package. Tracker equivalence test: the moved tracker
  gives the same points as the original on the same detections.
- **U5 Tracking thread.** `bouncer/vision/pipeline.py`: camera reader threads push detections to a queue; one thread
  feeds the tracker and hands each new point to its listeners (the UDP sender first) as soon as it exists. The
  delay-lock search runs off that thread and installs its result through a command. The window
  (`bouncer/vision/preview.py`) only reads snapshots; same keys as before. A headless mode for the lab. The sender
  reports each point's age at send (pairing wait plus processing), the number the sim's camera latency needs.
- **U6 Settings, logging, lint, CI.** Tuned detector settings under `config/`; library modules log instead of print;
  ruff (lint only, no reformat) with the real findings fixed; a GitHub Actions workflow running ruff and pytest; an
  architecture test that enforces the layering.
- **U7 Docs.** README, `docs/control-and-simulation.md` (was `sim/README.md`), lab bring-up commands and the
  deployment choice (both processes on Windows, or control in WSL2 with link version 2), spike README.
- **U8 Review.** One correctness pass over the whole diff (done in this session: subagents need the user's consent),
  fixes, re-run of tests and the 200 drops.

## Progress (2026-12-17, overnight)

| Unit | Commit | Status |
|---|---|---|
| U0 Evidence | (results folders) | Done. Pairing wait: 113 -> 71/200 at 800x600; with the old window loop 58/200 (`results/20261216-223507-vision-pipeline-latency`). Drop-set baseline 141/200. |
| U1 Plan and architecture | a4b4c62 | Done. |
| U2 Ball link version 2 | 3d630b8 | Done; cherry-picks onto `refactor/arch-combined` on its own. |
| U3 Package | 599fa97 | Done. 200 drops identical, drop by drop. |
| U4 Vision into the package | 67e0a28 | Done. Golden test against the original tracker (`tests/data/tracker_golden.npz`). Behaviour changes: the default calibration is the newest complete session (was a fixed 2026-12-13 one); a calibration at another capture mode is refused. |
| U5 Tracking thread | adafbda | Done, with `--headless`. Fake cameras end to end: age at send p50 ~10 ms (pairing wait included). |
| U6 Lint, logging, CI | ef7aa27 | Done. CI replayed locally on a fresh clone (Python 3.12, pip): ruff clean, all tests pass. |
| U7 Docs | 970619f | Done, with a command-line test (every command's `--help`; the README lists them all). |
| U8 Review | 0c92221 | Done: one correctness pass over f13af77..HEAD. Fixed: a camera callback cleared by another thread between the check and the call (a crash at shut-down, also in `latency-check`). Added: a take written by the live tracker reads back through every reader. 200 drops: 141/200, every drop identical to the baseline apart from wall time (`results/20261216-232817-refactor-regression`). 295 tests pass. |
| Camera check, 2026-12-17 | (this commit) | The cameras were plugged into the laptop. Both Arducams through the package on Windows (`cam-check --headless`): 800×600 MJPG at 2 ms, 120.6 fps each, none dropped or repeated. `track --headless` with a stand-in calibration (nominal intrinsics) starts, takes the background and stops cleanly; the tracking thread takes 0.12–0.18 ms per frame. Found: Windows hands the frames over on a 16 ms tick, so arrival stamps run 0–12 ms late (standard deviation 3 ms); numbers in CAMERAS.md §4 (timestamp row). Not done: tracking with a real calibration (the cameras were off the bar, and no calibration is on this machine) and `latency-check`. |
| Merge into `main`, 2026-12-17 | 231a6a8 | Pick-and-place from `refactor/arch-combined` merged and moved into the package as `bouncer/pickplace/`; repo rules in `CLAUDE.md`; old branches kept as tags `archive/*`. First CI run on GitHub ([50079657364](https://github.com/Auktet08/Furry-Balls-Plopped-Menacingly-on-the-Table/actions/runs/50079657364)): ruff clean and 310 tests passed, none skipped, on Python 3.12 and 3.14. |

Not verified: tracking with a real 800×600 calibration, `latency-check` and the arm (the last section). The CI
workflow has run on GitHub since (merge row above).

## Out of scope

- ROS 2 packages (see the ADR for the bridge path).
- Any change to the control law, its defaults, or the simulator's physics.
- Reformatting (a formatter over the whole tree would bury the real changes).
- A full type-checking pass; types are added on the new and changed interfaces only.
- Lock files for both venvs on both OSes (needs the Windows machine; versions known to work are listed in the
  README).

## Hardware checks left for the lab (cannot be done here)

- The tracking thread with real cameras: points per second, age at send, no frame drops with the window open.
  (2026-12-17: it starts and stops on the real cameras, with a stand-in calibration; the rest needs a real
  calibration and a ball.)
- Link version 2 across Windows and WSL2 if the control process runs in WSL2 (the clock mapping is tested here with
  simulated clocks over a real socket, not across the Hyper-V switch).
- `lite6_check`, motion test and bouncing are unchanged in behaviour, but they run from new commands.
