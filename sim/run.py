"""Run one simulated bounce episode.

    .venv/bin/python -m sim.run [--set control.mirror.tau_lag=0.05 ...]   # writes sim/results/<stamp>-<label>/
    .venv/bin/python -m sim.run --video                                     # also renders video.mp4 there
    .venv/bin/python -m sim.run --view                                      # then plays it in the MuJoCo viewer

--config loads a full config.json (e.g. from an earlier result folder); --set then overrides single fields by their
dotted path in RunConfig (values are JSON: numbers, true/false, null, [lists]). A result folder holds config.json,
summary.json, bounces.json and cycles.npz (the control loop's per-tick log, sim/cycle_log.py).
"""

import argparse
import json
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from sim.config import RunConfig

RESULTS = Path(__file__).resolve().parent / "results"


def new_result_dir(label):
    """sim/results/<YYYYMMDD-HHMMSS>-<label>/, never an existing folder (a -2, -3 ... suffix if taken, also when
    several runs start in the same second: mkdir itself claims the name)."""
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    RESULTS.mkdir(parents=True, exist_ok=True)
    k = 1
    while True:
        path = RESULTS / (f"{stamp}-{label}" if k == 1 else f"{stamp}-{label}-{k}")
        try:
            path.mkdir()
            return path
        except FileExistsError:
            k += 1


def write_json(path, obj):
    Path(path).write_text(json.dumps(obj, indent=1, default=_to_json))


def _to_json(x):
    if isinstance(x, np.generic):
        return x.item()
    if isinstance(x, np.ndarray):
        return x.tolist()
    raise TypeError(type(x))


def apply_overrides(cfg, assignments):
    """Set fields of a RunConfig by dotted path: ["control.mirror.tau_lag=0.05", "physics.e_n=0.8"]. Values are
    parsed as JSON where possible (else kept as strings). Unknown paths are an error."""
    for item in assignments or []:
        path, _, text = item.partition("=")
        if not text:
            raise ValueError(f"--set {item!r}: expected path=value")
        try:
            value = json.loads(text)
        except json.JSONDecodeError:
            value = text
        *parents, name = path.split(".")
        obj = cfg
        for p in parents:
            obj = getattr(obj, p)
        if not hasattr(obj, name):
            raise ValueError(f"--set {item!r}: {type(obj).__name__} has no field {name!r}")
        setattr(obj, name, value)
    return cfg


def add_config_args(ap):
    ap.add_argument("--config", help="start from this config.json (a RunConfig)")
    ap.add_argument("--set", action="append", default=[], metavar="PATH=VALUE",
                    help="override one RunConfig field, e.g. control.mirror.tau_lag=0.05 (repeatable)")
    ap.add_argument("--seed", type=int)


def config_from_args(a):
    cfg = RunConfig.load(a.config) if a.config else RunConfig()
    if a.seed is not None:
        cfg.seed = a.seed
    return apply_overrides(cfg, a.set)


def headless(cfg, label, video=False):
    from sim.world import run_episode
    out = new_result_dir(label)
    cfg.save(out / "config.json")
    t0 = time.perf_counter()
    summary, log, cycles, trace = run_episode(cfg, record=True)
    write_json(out / "summary.json", summary)
    write_json(out / "bounces.json", log)
    write_json(out / "timing.json", {"wall_s": time.perf_counter() - t0})
    np.savez(out / "cycles.npz", **cycles)
    if video:
        from sim import scene
        render_video(scene.model_for(cfg.physics), cfg, trace, out / "video.mp4")
    return out, summary, trace


def render_video(m, cfg, trace, path, fps=30, size=(720, 1280)):
    """Render a recorded run offscreen to an mp4 (MuJoCo Renderer + OpenCV). -> number of frames written."""
    import cv2
    import mujoco
    from sim import scene
    d = mujoco.MjData(m)
    arm = scene.Arm(m)
    bq = m.jnt_qposadr[m.body_jntadr[m.body("ball").id]]
    T = np.asarray(trace["t"])
    cam = mujoco.MjvCamera()
    cam.lookat[:] = np.asarray(cfg.control.face_nominal) * [1, 0.75, 1] + [0, 0, 0.10]
    cam.distance, cam.azimuth, cam.elevation = 1.3, -35, -10
    h, w = size
    out = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
    n = 0
    with mujoco.Renderer(m, h, w) as r:
        for t in np.arange(T[0], T[-1], 1 / fps):
            i = min(int(np.searchsorted(T, t)), len(T) - 1)
            d.qpos[arm.qadr] = trace["q"][i]
            d.qpos[bq:bq + 3] = trace["ball"][i]
            mujoco.mj_forward(m, d)
            r.update_scene(d, cam)
            out.write(cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR))
            n += 1
    out.release()
    return n


def replay_in_viewer(m, cfg, trace):
    """Play a recorded run back in real time in the MuJoCo viewer, looping."""
    import mujoco
    import mujoco.viewer
    from sim import scene
    d = mujoco.MjData(m)
    arm = scene.Arm(m)
    bq = m.jnt_qposadr[m.body_jntadr[m.body("ball").id]]
    T = np.asarray(trace["t"])
    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.lookat[:] = np.asarray(cfg.control.face_nominal) * [1, 0.75, 1] + [0, 0, 0.10]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 1.5, -35, -12
        t0 = time.perf_counter()
        while v.is_running():
            i = int(np.searchsorted(T, time.perf_counter() - t0 + T[0]))
            if i >= len(T):
                t0 = time.perf_counter()
                continue
            with v.lock():
                d.qpos[arm.qadr] = trace["q"][i]
                d.qpos[bq:bq + 3] = trace["ball"][i]
                mujoco.mj_forward(m, d)
            v.sync()
            time.sleep(1 / 120)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--label", default="run")
    ap.add_argument("--video", action="store_true", help="also render video.mp4 (offscreen) into the result folder")
    ap.add_argument("--view", action="store_true", help="after the run, play it back in the MuJoCo viewer")
    add_config_args(ap)
    a = ap.parse_args()
    cfg = config_from_args(a)
    out, s, trace = headless(cfg, a.label, video=a.video)
    print(json.dumps({k: s[k] for k in ("pass", "failure", "survival_s", "bounces", "apex_last3s",
                                         "impact_speed_ratio_median", "guard_ticks")}, indent=1))
    e = s["envelope"]
    print(f"peak TCP {e['peak_tcp_speed']:.3f} m/s, {e['peak_tcp_acc']:.2f} m/s^2; envelope violation: "
          f"{e['violation']}; arm clamp ticks {s['arm_clamp_ticks']}")
    print(out)
    if a.view:
        from sim import scene
        replay_in_viewer(scene.model_for(cfg.physics), cfg, trace)


if __name__ == "__main__":
    main()
