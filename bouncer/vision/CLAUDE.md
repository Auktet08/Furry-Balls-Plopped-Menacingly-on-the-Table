# The stereo lane: `bouncer/vision/`

The two cameras and the stereo tracker, for both tasks. The root `CLAUDE.md` holds the rules for the whole
repository; this file adds the lane's own. Branches are `stereo/<topic>`, each in its own worktree (root sections 6
and 7).

This lane owns a task-neutral layer, so its rule is the opposite of a task's: nothing ball-, can- or
bounce-specific goes in here. Each task plugs in its own detector (`Detector`) and event finder
(`LiveTracker(detector_factory=..., events=...)`, `TrackingPipeline(events=...)`); a still object is located with
`Stereo.locate_static` (`docs/architecture.md` section 5).

## What the lane owns

- `camera.py` (the Arducams: reader threads, stamps), `stereo.py` (triangulation, `Tracker3D`, `locate_static`,
  the delay search), `transform.py` (tracker to base), `pipeline.py` (the tracking thread), `live.py` (`track`),
  `takes.py`, `track_file.py`, `preview.py`, and `detector.py`'s `Detector` protocol.
- The camera commands in `bouncer/tools/`: `cam-check`, `detect-tune`, `latency-check`, `fit-transform`. They import
  no task (root rule 5).
- The stereo group in `COMMANDS` (`bouncer/__main__.py`) and in the README's command table.

## Its check

- `python -m pytest`: the tracker golden test (`tests/test_stereo.py`, a recorded take whose output must not
  change), the synthetic stereo rig (`tests/stereo_rig.py`), the contracts (`tests/test_vision_contracts.py`).
  Then `ruff check bouncer tests`.
- The bounce sender runs on this layer live, and no simulation covers that path. A change to the tracker's timing
  or output needs evidence on a recorded take (`track --replay`, `send replay`).

## What it must not touch

- This layer imports only the shared modules (root rule 2): no task, no `robot/`, no `tools/`. aniposelib is
  imported only inside functions (rule 6); OpenCV may be imported at module level.
- Two venvs: the cameras work only from Windows (`.venv-calib`, its Python run from WSL), which also holds aniposelib
  and `opencv-python<5`. The tests run in `.venv`.
- Calibrations: each one is a new `calib/<session>/` folder; never overwrite or delete one. Moving or refocusing a
  camera makes every lane's calibration stale, so tell the user. Camera time is booked one lane at a time.

## Open debt (root section 4)

- Bounce's code still lives here: `detector.py`'s `BallDetector`, `events.py`, the window's bounce line
  (`preview.py`), the replay's events (`takes.py`), and `track` passing them in (`live.py`). Move them to
  `bouncer/bounce/` as a shared branch, together with bounce's callers.
- The stereo calibration procedure isn't versioned: `record_calib.py`, `run_calib.py` and `desk_frame.py` live in
  `calib/`, which git ignores. Bring them into the package as commands.
- Camera to base without the paddle: `fit_transform` uses the paddle face as its target. Pick-and-place needs a
  procedure that works with either tool.
- Windows hands the frames over on a 16 ms tick, so arrival stamps run 0 to 12 ms late (`CAMERAS.md`). Stamping on
  the fitted frame clock in `camera.py` should remove most of it.
- Open question: whether the stamp-alias candidate earns its frame of pairing wait (`docs/architecture.md`
  section 3).
