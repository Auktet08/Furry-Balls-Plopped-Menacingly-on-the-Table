"""The control process (process 2) on the command line: the real-time loop (bouncer/bounce/control/loop.py) fed by
UDP ball points (bouncer/bounce/ball_link.py), driving the real Lite 6 or a simulated ghost arm.

    python -m bouncer live --backend sim --view                # ghost: real ball points, simulated arm drawn
    python -m bouncer live --backend lite6 --ip 192.168.1.x    # the real Lite 6 (hand on the e-stop)
    python -m bouncer send live ...                            # then the vision process (bouncer/bounce/sender.py),
                                                               # from the camera venv
    Options: --config/--set (a RunConfig), --seconds, --port, --bind, --log. Each run writes config.json,
    summary.json and cycles.npz under results/<stamp>-live-<backend>/.
"""

import argparse
from pathlib import Path

import numpy as np

from bouncer.bounce.control.cycle_log import CycleLogger
from bouncer.bounce.control.loop import ControlLoop
from bouncer.bounce.control.realtime import RealClock, raise_process_priority

VIEW_EVERY = 8                      # ticks between viewer frames (250 Hz / 8 ~ 31 fps)


def build_backend(kind, cfg, arm, q_start, ip=None):
    """The arm backend for `kind` ("sim": the command-path model; "lite6": the real arm, connected and parked at
    the start pose). cfg: RunConfig."""
    if kind == "sim":
        from bouncer.bounce.sim.backend import MuJoCoSimBackend
        return MuJoCoSimBackend(cfg.control, cfg.arm, arm, q_start, np.random.default_rng(cfg.seed))
    from bouncer.bounce.paddle import guard_limits, paddle_tool
    from bouncer.config import Lite6Config
    from bouncer.robot.lite6 import Lite6Backend
    lite6_cfg = Lite6Config(ip=ip) if ip else Lite6Config()
    ctl = cfg.control
    backend = Lite6Backend(lite6_cfg, arm, paddle_tool(arm, lite6_cfg), ctl.guard,
                           guard_limits(ctl.guard, ctl.face_nominal), q_start)
    backend.connect()                 # enables the arm, sets payload and TCP, moves slowly to q_start, Mode 1
    return backend


def ghost_viewer(arm, backend, loop):
    """A MuJoCo passive viewer drawing the arm at its reported joint angles and the ball at its latest point.
    -> (on_tick callback, close function)."""
    import mujoco
    import mujoco.viewer
    m = arm.m
    d = mujoco.MjData(m)
    ball_adr = m.jnt_qposadr[m.body("ball").jntadr[0]]
    viewer = mujoco.viewer.launch_passive(m, d)

    def on_tick(k, t):
        if k % VIEW_EVERY or not viewer.is_running():
            return
        q = getattr(backend, "q_actual", None)
        d.qpos[arm.qadr] = q if q is not None else backend.guard.q_cmd
        if loop.predictor.arc_points:
            d.qpos[ball_adr:ball_adr + 3] = loop.predictor.arc_points[-1][1]
        mujoco.mj_kinematics(m, d)
        viewer.sync()

    return on_tick, viewer.close


def main(argv=None):
    from bouncer import scene
    from bouncer.bounce.ball_link import PORT, UdpBallSource
    from bouncer.bounce.config import add_config_args, config_from_args
    from bouncer.results import new_result_dir, write_json

    ap = argparse.ArgumentParser(prog="bouncer live", description=__doc__.split("\n\n")[0])
    ap.add_argument("--backend", choices=("sim", "lite6"), required=True)
    add_config_args(ap)               # --config (a RunConfig: its control, and for sim its arm response), --set, --seed
    ap.add_argument("--seconds", type=float, default=0.0, help="run time, s (0: until Ctrl+C)")
    ap.add_argument("--port", type=int, default=PORT, help=f"UDP port to listen on (default {PORT})")
    ap.add_argument("--bind", default="127.0.0.1",
                    help="address to listen on (default 127.0.0.1; 0.0.0.0 when the vision process sends from another "
                         "machine, or from Windows into WSL2 in NAT networking mode)")
    ap.add_argument("--ip", help="lite6: the arm's IP address (default: Lite6Config.ip)")
    ap.add_argument("--log", help="cycle log .npz (default: results/<stamp>-live-<backend>/cycles.npz)")
    ap.add_argument("--view", action="store_true", help="sim: draw the ghost arm and the ball in the MuJoCo viewer")
    ap.add_argument("--yes", action="store_true", help="lite6: don't ask before the slow move to the start pose")
    a = ap.parse_args(argv)

    cfg = config_from_args(a)
    out = Path(a.log).parent if a.log else new_result_dir(f"live-{a.backend}")
    log_path = Path(a.log) if a.log else out / "cycles.npz"
    cfg.save(out / "config.json")

    arm = scene.Arm(scene.model_for(cfg.physics))
    q_start = scene.start_q(arm.m, cfg.control.face_nominal, cfg.control.handle_heading_deg)
    if a.backend == "lite6" and not a.yes:
        input("The arm will enable and move slowly to the start pose (J3 can travel up to ~260 deg). "
              "Hand on the e-stop, then press Enter (Ctrl+C to abort) ")
    source = UdpBallSource(port=a.port, host=a.bind)   # bound before the arm moves: a taken port fails here
    print(f"listening for ball points on udp://{a.bind}:{a.port}")
    backend, close_viewer = None, None
    try:                              # from here on, whatever happens, the arm is stopped (backend.shutdown)
        backend = build_backend(a.backend, cfg, arm, q_start, a.ip)
        print(f"process priority: {raise_process_priority()}")
        loop = ControlLoop(cfg.control, backend, source, RealClock(), CycleLogger(log_path))
        on_tick, close_viewer = ghost_viewer(arm, backend, loop) if a.view else (None, None)
        print(f"control loop at {cfg.control.loop.rate_hz:.0f} Hz on the {a.backend} backend; Ctrl+C to stop")
        stale = source.discard_pending()   # what queued during the start move is old: the predictor never sees it
        if stale:
            print(f"discarded {stale} ball point(s) that arrived during start-up")
        result = loop.run(duration=a.seconds or None, on_tick=on_tick)   # shuts the backend down, writes the log
    finally:
        if backend is not None:
            backend.shutdown()        # idempotent: a no-op after loop.run's own shutdown
        source.close()
        if close_viewer is not None:
            close_viewer()

    late_ms = 1000 * result["late_s"]
    report = {"backend": a.backend, "ticks": result["ticks"], "skipped_ticks": result["skipped"],
              "episodes": loop.episodes, **source.stats(),
              "late_ms": {"p50": float(np.percentile(late_ms, 50)), "p99": float(np.percentile(late_ms, 99)),
                          "max": float(late_ms.max())} if len(late_ms) else None}
    write_json(out / "summary.json", report)
    print(f"{report['ticks']} ticks ({result['skipped']} skipped after stalls), {report['episodes']} episodes, "
          f"{source.received} points ({source.lost} lost, {source.stale} too old, {source.refused} refused packets "
          f"of another link version)")
    if report["clock_offset_s"] is not None:
        print(f"vision clock -> control clock offset: {report['clock_offset_s']:+.6f} s")
    if report["late_ms"]:
        lm = report["late_ms"]
        print(f"tick lateness ms: p50 {lm['p50']:.2f}  p99 {lm['p99']:.2f}  max {lm['max']:.2f}")
    print(f"cycle log: {log_path}")


if __name__ == "__main__":
    main()
