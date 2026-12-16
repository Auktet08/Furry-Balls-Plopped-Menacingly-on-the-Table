"""Run one bounce episode.

    .venv/bin/python -m sim.run --headless [options]        # writes sim/results/<stamp>-<label>/
    .venv/bin/mjpython -m sim.run --view [options]          # MuJoCo viewer (macOS needs mjpython), real time
    .venv/bin/python -m sim.run --video [options]           # also renders video.mp4 into the result folder

Options set the most-used config fields; --config loads a full config.json (e.g. from an earlier result folder)
and the options then override it. A result folder holds config.json, summary.json and bounces.json.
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
    """sim/results/<YYYYMMDD-HHMMSS>-<label>/, never an existing folder."""
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    path = RESULTS / f"{stamp}-{label}"
    k = 2
    while path.exists():
        path = RESULTS / f"{stamp}-{label}-{k}"
        k += 1
    path.mkdir(parents=True)
    return path


def write_json(path, obj):
    Path(path).write_text(json.dumps(obj, indent=1, default=_np))


def _np(x):
    if isinstance(x, np.generic):
        return x.item()
    if isinstance(x, np.ndarray):
        return x.tolist()
    raise TypeError(type(x))


def add_config_args(ap):
    ap.add_argument("--config", help="start from this config.json")
    ap.add_argument("--arm", choices=("lite6", "ur10e", "ur5e"),
                    help="start from this arm's defaults (working point, mount, joint clamps); default lite6")
    ap.add_argument("--cell", action=argparse.BooleanOptionalAction,
                    help="put the arm in the cell of workspace_bounds/bounds.yaml (drawn only, no collisions)")
    ap.add_argument("--strategy", choices=("mirror", "rhythm"), help="mirror law (default) or the rhythm baseline")
    ap.add_argument("--seed", type=int)
    ap.add_argument("--duration", type=float)
    ap.add_argument("--lag", type=float, help="total command-path lag, s")
    ap.add_argument("--dead-share", type=float)
    ap.add_argument("--en", type=float, help="normal restitution")
    ap.add_argument("--et", type=float, help="tangential restitution")
    ap.add_argument("--rc", type=float, help="paddle curvature radius, m (omit or 0: flat)")
    ap.add_argument("--stages", type=int, nargs="+", help="controller stages, e.g. 1 5")
    ap.add_argument("--drop-height", type=float)
    ap.add_argument("--drop-phase", type=float, help="paddle phase at release, rad (default: lands on time)")
    ap.add_argument("--drop-dx", type=float)
    ap.add_argument("--drop-dy", type=float)
    ap.add_argument("--shape", choices=("sine", "lowpeak", "still"))
    ap.add_argument("--latency", type=float, help="camera glass-to-glass latency, s")
    ap.add_argument("--params", help="controller parameter file to apply (sim/params/*.json; the rhythm's are in "
                    "sim/params/rhythm/)")
    ap.add_argument("--alpha0", type=float, help="mirror: alpha at the target apex (default: from the design)")
    ap.add_argument("--energy-gain", type=float, help="mirror: alpha per metre of apex error")
    ap.add_argument("--lag-err", type=float, help="mirror: assumed lag minus the true lag, s")
    ap.add_argument("--level-first", action=argparse.BooleanOptionalAction,
                    help="keep the face level at the first commitment after a drop (default: on for the mirror)")


def config_from_args(a):
    if a.config and a.arm:
        raise SystemExit("--arm and --config both choose the arm; give one")
    c = RunConfig.load(a.config) if a.config else RunConfig.for_arm(a.arm or "lite6")
    sets = {"strategy": ("strategy",), "seed": ("seed",), "duration": ("duration",), "lag": ("command", "lag"),
            "dead_share": ("command", "dead_share"), "en": ("physics", "e_n"), "et": ("physics", "e_t"),
            "stages": ("controller", "stages"), "drop_height": ("drop", "height"), "drop_phase": ("drop", "phase"),
            "drop_dx": ("drop", "dx"), "drop_dy": ("drop", "dy"), "shape": ("stroke", "shape"),
            "latency": ("camera", "latency"), "alpha0": ("mirror", "alpha0"),
            "energy_gain": ("mirror", "energy_gain"), "lag_err": ("mirror", "lag_err"),
            "level_first": ("controller", "level_first"), "cell": ("physics", "cell")}
    for arg, path in sets.items():
        val = getattr(a, arg)
        if val is not None:
            obj = c
            for p in path[:-1]:
                obj = getattr(obj, p)
            setattr(obj, path[-1], val)
    if a.rc is not None:
        c.physics.paddle_rc = a.rc or None
    if a.params:
        stored = json.loads(Path(a.params).read_text())
        apply_params(c, stored["controller"])
        if a.stages is None and "stages" in stored:       # run the stages the set was validated with
            c.controller.stages = stored["stages"]
        if a.strategy is None:                             # ... and its strategy (sets stored before the mirror law
            c.strategy = stored.get("strategy", "rhythm")  # are the rhythm's)
    return c


def apply_params(cfg, params):
    """Copy stored controller parameters (and the stroke's a_impact) into cfg."""
    for k, v in params.items():
        if k == "a_impact":
            cfg.stroke.a_impact = v
        else:
            setattr(cfg.controller, k, v)


def headless(cfg, label, video=False):
    from sim.world import model_for, run_episode
    out = new_result_dir(label)
    cfg.save(out / "config.json")
    t0 = time.perf_counter()
    summary, log, *trace = run_episode(cfg, record=video)
    write_json(out / "summary.json", summary)
    write_json(out / "bounces.json", log)
    write_json(out / "timing.json", {"wall_s": time.perf_counter() - t0})
    if video:
        render_video(model_for(cfg.physics)[0], cfg, trace[0], out / "video.mp4")
    return out, summary


def render_video(m, cfg, trace, path, fps=30, size=(720, 1280)):
    """Render a recorded run offscreen to an mp4 (MuJoCo Renderer + OpenCV). -> number of frames written."""
    import cv2
    import mujoco
    from sim import scene
    d = mujoco.MjData(m)
    arm = scene.Arm(m)
    bq = m.jnt_qposadr[m.body_jntadr[m.body("ball").id]]
    T = np.array(trace["t"])
    cam = mujoco.MjvCamera()
    cam.lookat[:] = np.asarray(cfg.face) * [1, 0.75, 1] + [0, 0, 0.10]    # paddle, gripper and forearm in view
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


def view(cfg):
    from sim.world import model_for, run_episode
    summary, log, trace = run_episode(cfg, record=True)
    print(json.dumps({k: summary[k] for k in ("pass", "failure", "survival_s", "bounces", "apex_last3s")}))
    replay_in_viewer(model_for(cfg.physics)[0], cfg, trace)


def replay_in_viewer(m, cfg, trace):
    """Play a recorded run back in real time: the ball and the arm, from the trace (2 kHz -> 500 Hz)."""
    import mujoco
    import mujoco.viewer
    from sim import scene
    d = mujoco.MjData(m)
    arm = scene.Arm(m)
    ball = m.body("ball").id
    bq = m.jnt_qposadr[m.body_jntadr[ball]]
    T = np.array(trace["t"])
    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.lookat[:] = np.asarray(cfg.face) * [1, 0.75, 1] + [0, 0, 0.10]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 1.5, -35, -12
        t0 = time.perf_counter()
        while v.is_running():
            t = time.perf_counter() - t0 + T[0]
            i = int(np.searchsorted(T, t))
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
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--headless", action="store_true", help="(default) run without a window, write a result folder")
    mode.add_argument("--view", action="store_true", help="run, then play it back in the MuJoCo viewer")
    ap.add_argument("--label", default="run")
    ap.add_argument("--video", action="store_true", help="also render video.mp4 (offscreen) into the result folder")
    add_config_args(ap)
    a = ap.parse_args()
    cfg = config_from_args(a)
    if a.view:
        view(cfg)
        return
    out, s = headless(cfg, a.label, video=a.video)
    print(json.dumps({k: s[k] for k in ("pass", "failure", "survival_s", "bounces", "apex_last3s",
                                         "first_timing_err_ms")}, indent=1))
    e = s["envelope"]
    print(f"peak TCP {e['peak_tcp_speed']:.3f} m/s, {e['peak_tcp_acc']:.2f} m/s^2; envelope violation: "
          f"{e['violation']}; clamps {s['clamps']}")
    print(out)


if __name__ == "__main__":
    main()
