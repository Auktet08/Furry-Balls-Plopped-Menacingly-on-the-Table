"""Run one simulated bounce episode.

    .venv/bin/python -m bouncer sim [--set control.mirror.tau_lag=0.05 ...]   # writes results/<stamp>-<label>/
    .venv/bin/python -m bouncer sim --video                                     # also renders video.mp4 there
    .venv/bin/python -m bouncer sim --view                                      # then plays it in the MuJoCo viewer
    .venv/bin/python -m bouncer sim --level L1 --view                           # perfect ball data, the Lite 6

--config loads a full config.json (e.g. from an earlier result folder); --set then overrides single fields by their
dotted path in RunConfig (values are JSON: numbers, true/false, null, [lists]). --level applies one of the
simulation's levels (bouncer/bounce/sim/levels.py) before --set. A result folder holds config.json,
summary.json, bounces.json and cycles.npz (the control loop's per-tick log, bouncer/bounce/control/cycle_log.py).
"""

import argparse
import json
import time

import numpy as np

from bouncer.bounce.config import add_config_args, config_from_args
from bouncer.bounce.sim.levels import DESCRIPTIONS, LEVELS
from bouncer.results import new_result_dir, write_json


def headless(cfg, label, video=False):
    from bouncer.bounce.sim.world import run_episode
    out = new_result_dir(label)
    cfg.save(out / "config.json")
    t0 = time.perf_counter()
    summary, log, cycles, trace = run_episode(cfg, record=True)
    write_json(out / "summary.json", summary)
    write_json(out / "bounces.json", log)
    write_json(out / "timing.json", {"wall_s": time.perf_counter() - t0})
    np.savez(out / "cycles.npz", **cycles)
    if video:
        from bouncer import scene
        render_video(scene.model_for(cfg.physics), cfg, trace, out / "video.mp4")
    return out, summary, trace


def render_video(m, cfg, trace, path, fps=30, size=(720, 1280)):
    """Render a recorded run offscreen to an mp4 (MuJoCo Renderer + OpenCV). -> number of frames written."""
    import cv2
    import mujoco

    from bouncer import scene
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

    from bouncer import scene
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


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer sim", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--label", default="run")
    ap.add_argument("--video", action="store_true", help="also render video.mp4 (offscreen) into the result folder")
    ap.add_argument("--view", action="store_true", help="after the run, play it back in the MuJoCo viewer")
    ap.add_argument("--level", choices=list(LEVELS),
                    help="a simulation level, applied before --set: "
                         + "; ".join(f"{k} {v}" for k, v in DESCRIPTIONS.items()))
    add_config_args(ap)
    a = ap.parse_args(argv)
    cfg = config_from_args(a, LEVELS[a.level] if a.level else ())
    out, s, trace = headless(cfg, a.label, video=a.video)
    print(json.dumps({k: s[k] for k in ("pass", "failure", "survival_s", "bounces", "apex_last3s",
                                         "impact_speed_ratio_median", "guard_ticks")}, indent=1))
    e = s["envelope"]
    print(f"peak TCP {e['peak_tcp_speed']:.3f} m/s, {e['peak_tcp_acc']:.2f} m/s^2; envelope violation: "
          f"{e['violation']}; arm clamp ticks {s['arm_clamp_ticks']}")
    print(out)
    if a.view:
        from bouncer import scene
        replay_in_viewer(scene.model_for(cfg.physics), cfg, trace)


if __name__ == "__main__":
    main()
