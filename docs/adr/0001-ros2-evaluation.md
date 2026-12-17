# ADR 0001: ROS 2 for the stereo perception path? Not now; adopt its patterns in plain Python

- **Status:** proposed (2026-12-17, refactor branch `refactor/industry-standard`). The user decides.
- **Context:** a design note pasted on 2026-12-16 proposed rebuilding the stereo perception as ROS 2 packages on
  native Windows (Pixi): `stereo_interfaces` (custom `Detection2D` / `Target3D` messages) and `stereo_perception`
  (one `LifecycleNode` per camera for capture and 2D detection, a triangulator node with an
  `ApproximateTimeSynchronizer`, static TF from the calibration, one YAML file, an event-driven launch file).
- **Decision (recommended):** keep the two-process design without ROS 2 for the lab work, and bring the note's sound
  patterns into the existing code (this branch). Make the vision process's output easy to bridge into ROS 2 later.

## What the note gets right, and where the code already is

| The note's point | Where this repository stands (before this branch) | This branch |
|---|---|---|
| Native Windows for the cameras, not WSL2 + usbipd | Done on 2026-12-16 (commit 1fd0828): WSL needs usbipd and adds delay | Docs and the inter-process link now follow it (see "The clock problem" below) |
| DirectShow, MJPG, fixed exposure, one camera per USB controller | Done (`bouncer/vision/camera.py`, then `spike/cams.py`; CAMERAS.md: MJPG set last, 2 ms exposure, ~105-121 fps each) | Unchanged, moved into the package |
| Contracts in their own package, no overloaded fields | One 40-byte UDP packet with magic and version (`bouncer/ball_link.py`) | Version 2: adds the send time, so stamps survive a change of clock (below) |
| Collapsed hot path: raw frames never cross a process boundary | Done, and more collapsed than the note: capture, detection, pairing and triangulation all run in one process; only 3D points leave it | Unchanged |
| A capture thread per camera that stamps frames on arrival | Done (`cams.Camera` reader threads stamp with `perf_counter`) | Unchanged |
| The executor stays responsive: nothing slow sits on the hot path | **Not done.** The stereo tracker is driven from the OpenCV window loop (`track3d.live`, behind `cv2.waitKey(5)` and the drawing), so every 3D point waits for the window | Fixed: a tracking thread emits each point as soon as its frames are in; the window only reads snapshots |
| Lifecycle: configure, activate, deactivate, clean up | Partly: the arm backend has `connect()` / `shutdown()` with a guaranteed stop; cameras open in their constructor | Explicit start/stop on the pipeline, context managers on cameras |
| One parameter file, static TF, deterministic bring-up | Control: one dataclass tree with a JSON round-trip, saved with every run. Vision: settings spread over module constants, `detect_params.json` and flags | Package layout, one entry point (`python -m bouncer ...`), tuned files under `config/` |

## Why not ROS 2 now

1. **Latency is the budget that decides the pass rate, and ROS 2 adds to it without removing anything.** In the
   sim (`results/20261216-210934-camera-windows-fps-latency`, guard and arm at 20 rad/s²), camera latency 25 / 40 /
   60 / 80 ms passes 149 / 130 / 81 / 43 of 200 drops: around today's operating point every extra millisecond costs
   one to two and a half drops. The note's design adds a DDS hop between capture and triangulation, Python executor
   scheduling on both sides of it, and a second hop to whatever consumes `/stereo/target_3d`. Each hop is small on
   one machine, but it is added delay and jitter, and nothing in the note removes delay to pay for it. The cheaper
   latency win is the one above: take the tracker off the window loop. Measured in the sim
   (`results/20261216-223507-vision-pipeline-latency`, 800x600): the delays already inside the vision process
   (the tracker's wait for camB's next frame, and an estimated 5 ms of window loop) take the chosen mode from
   113/200 to 58/200; the window loop alone is worth about 13 drops.
2. **The note's pairing is a step back.** An `ApproximateTimeSynchronizer` with a 4 ms slop pairs the nearest
   frames of two free-running cameras. At the 2.4-4 m/s a ball reaches at the paddle, 4 ms is 10-16 mm of travel,
   triangulated as if both rays saw the same instant. `track3d.Tracker3D` already does better: it interpolates
   camB's 2D track to camA's stamp, corrects a measured inter-camera stamp offset (the delay lock) and tries camB at
   +/- one frame for stamp aliases. Per-point triangulation through aniposelib's `CameraGroup.triangulate`, as in
   the note's `StereoGeometry`, measured ~0.8 ms per point here against ~0.03 ms for the repository's own DLT
   (`Stereo`, checked equal within 0.2 mm), which is what pays for three alias candidates per frame.
3. **Windows is ROS 2's weakest platform, and the toolchain is heavy for a one-laptop rig.** Since Kilted the
   Windows install is Pixi/conda based; compiling anything, including a custom interface package like
   `stereo_interfaces` (rosidl generates C/C++ type support even for Python nodes), needs Visual Studio Build Tools
   with the C++ workload. Kilted, the release the Pixi instructions in the note were written for, reaches end of
   life in November 2026 (REP 2000). In July 2024 Open Robotics wrote that Windows support is costly and "has
   become stagnant", and surveyed its users before changing how it is supported. DDS discovery between Windows and
   WSL2 needs WSL's mirrored networking and firewall rules. None of this is impossible; all of it is setup risk on a
   laptop that has one lab weekend.
4. **The control side, which the note doesn't cover, should not go into a Python executor.** The 250 Hz Mode 1
   stream to the Lite 6 runs on a fixed schedule with no allocation per tick and the garbage collector off in play
   (`bouncer/control/loop.py`). A Python ROS 2 timer callback on Windows would add scheduling jitter to the loop that streams
   joint targets to the arm.
5. **What ROS 2 would buy is tooling, not control quality:** rosbag/MCAP recording, Foxglove/RViz views, standard
   messages, TF. The repository records its own takes (`track.csv`, raw 2D detections, events, video) and cycle
   logs (`cycles.npz`), and the MuJoCo viewer shows the ghost arm.

## When to revisit

Any of these makes ROS 2 worth its cost: a second computer in the loop; more people working on the system; MoveIt or
`xarm_ros2` / `ros2_control` for anything other than the bounce stream; or recording and visualisation needs that the
take files no longer meet.

## How to add it later without touching the control loop

The vision process's output is one point stream (`bouncer/ball_link.py`, version 2: sequence number, capture and
send stamps, base-frame position). A ROS 2 bridge is a separate process that listens to that stream and publishes
`geometry_msgs/PointStamped` (frame `lite6_base`) plus a static transform from the tracker-to-base file, or a node
that takes a `TrackingPipeline` point listener (`bouncer/vision/pipeline.py`) and publishes from inside the vision
process. Neither changes the control process, and neither puts a DDS hop between the cameras and the arm.

## Sources

- Kilted Kaiju release notes (Windows install moved to Pixi/conda): https://docs.ros.org/en/lyrical/Releases/Release-Kilted-Kaiju.html
- Windows binary install, Lyrical (C++ needs Visual Studio Build Tools 2022, "Desktop development with C++"): https://docs.ros.org/en/lyrical/Installation/Windows-Install-Binary.html
- REP 2000, release dates and support windows (Kilted: May 2025 to November 2026): https://www.ros.org/reps/rep-2000.html
- "Feedback Requested: Future of ROS 2 Windows Support" (Open Robotics Discourse): https://discourse.openrobotics.org/t/feedback-requested-future-of-ros-2-windows-support/38847
- Repository measurements: CAMERAS.md (latency, frame timing), `bouncer/vision/stereo.py` (then `spike/track3d.py`) docstrings (pairing, triangulation
  cost), `results/` folders named above.
