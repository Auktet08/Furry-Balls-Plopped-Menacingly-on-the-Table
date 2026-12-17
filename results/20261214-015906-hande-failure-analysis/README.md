Failure analysis of the 200-drop nominal baseline (`../20261214-013111-hande-dropset-nominal-n200-baseline`).
Read-only replays; the scripts are analysis aids, not part of the sim package.

- `trace_failed.py <baseline folder> trace_n200.json`: replays each failed run from `failed_runs.json` with a
  trace of the frames and events the controller received, checks the replay matches the stored run, and
  classifies every uncommitted flight (frames available before the deadline, impact / apex events received).
  Output: `trace_n200.json` (per failed run: first commitment, flights, state at each impact).
- `first_impact.py first_impact.json`: re-runs all 200 drops and records the first commitment's tilt, the TCP
  tilt bias and the sideways speed after the first impact. Output: `first_impact.json`.

Run from the repository root with `PYTHONPATH=$PWD .venv/bin/python <script> ...`.
