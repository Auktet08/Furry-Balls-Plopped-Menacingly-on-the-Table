"""Replay the failed runs of a drop set with a read-only trace of what the controller saw, and classify every
uncommitted flight. Scratch analysis; nothing here changes the controller."""
import json, math, sys
from collections import Counter
import numpy as np
import sim.controller as ctl
from sim.config import RunConfig
from sim.world import run_episode, stroke_design

folder = sys.argv[1]
failed = json.load(open(f"{folder}/failed_runs.json"))
rows = []
for f in failed:
    cfg = RunConfig.from_dict(f["config"])
    seen = {"frames": [], "events": [], "target": []}
    orig_u, orig_t = ctl.Controller.update, ctl.Controller.target
    def upd(self, t, frames, events):
        for fr in frames:
            seen["frames"].append((t, fr[1], np.asarray(fr[2]).tolist()))
        for e in events:
            seen["events"].append((t, e["type"], e["t"]))
        return orig_u(self, t, frames, events)
    def tgt(self, t):
        p, n = orig_t(self, t)
        seen["target"].append((t, p.copy(), n.copy(), None if self.tilt_move is None else self.tilt_move[1],
                               None if self.xy_move is None else self.xy_move[1]))
        return p, n
    ctl.Controller.update, ctl.Controller.target = upd, tgt
    try:
        s, log = run_episode(cfg)
    finally:
        ctl.Controller.update, ctl.Controller.target = orig_u, orig_t
    assert s["pass"] == f["summary"]["pass"] and s["bounces"] == f["summary"]["bounces"], "replay differs"
    tr = s["t_release"]
    des = stroke_design(cfg)
    lag, margin = cfg.command.lag, cfg.controller.shift_margin
    b = log["bounces"]
    commits = [c["t"] - tr for c in log["commits"]]
    starts = [0.0] + [x["t"] for x in b]
    ends = [x["t"] for x in b] + [None]          # last flight: ended by the loss (or run end)
    flights = []
    for i, (t0, t1) in enumerate(zip(starts, ends)):
        if t1 is None:
            t1 = s["survival_s"]
            ended = "loss" if not s["survived"] else "end"
        else:
            ended = "impact"
        committed = any(t0 <= c < t1 for c in commits)
        deadline = t1 - (lag + margin + 0.05)
        fr = [x for x in seen["frames"] if t0 + ctl.EDGE_S < x[1] - tr < t1]           # this flight's frames
        fr_dl = [x for x in fr if x[0] - tr <= deadline]                                  # available by the deadline
        ev = [(t - tr, ty, te - tr) for t, ty, te in seen["events"] if t0 <= t - tr < t1]     # arrived in flight
        imp_ev = [e for e in ev if e[1] == "impact"]
        apx_ev = [e for e in ev if e[1] == "apex"]
        h = None
        if i > 0:
            a = [x["h"] for x in log["apexes"] if t0 < x["t"] < t1]
            h = a[0] if a else None
        flights.append(dict(i=i, t0=t0, t1=t1, dur=t1 - t0, ended=ended, committed=committed, apex_h=h,
                            frames=len(fr), frames_by_deadline=len(fr_dl),
                            impact_event_at=imp_ev[0][0] if imp_ev else None,
                            apex_event_at=apx_ev[0][0] if apx_ev else None, deadline=deadline))
    # first impact and first commitment
    c0 = log["commits"][0] if log["commits"] else None
    # tilt and its motion at each impact
    T = np.array([x[0] - tr for x in seen["target"]])
    at_imp = []
    for x in b:
        k = int(np.searchsorted(T, x["t"])) - 1
        _, p, n, tilt_end, xy_end = seen["target"][max(k, 0)]
        at_imp.append(dict(t=x["t"], tilt_deg=math.degrees(math.acos(min(1, n[2]))),
                           tilt_moving=tilt_end is not None and tilt_end - tr > x["t"],
                           xy_moving=xy_end is not None and xy_end - tr > x["t"],
                           paddle_xy_mm=(1000 * (p[:2] - np.asarray(cfg.face[:2]))).round(1).tolist(),
                           offset_mm=(1000 * np.asarray(x["offset"])).round(1).tolist(),
                           v_out_xy=np.round(x["v_out"][:2], 3).tolist(),
                           v_in_xy=np.round(x["v_in"][:2], 3).tolist(),
                           timing_err_ms=round(1000 * x["timing_err"], 1)))
    rows.append(dict(index=f["index"], failure=s["failure"], survival_s=s["survival_s"], bounces=s["bounces"],
                     commits=s["commits"], first_timing_err_ms=s["first_timing_err_ms"],
                     drop_h=cfg.drop.height, latency=cfg.camera.latency, dead_share=cfg.command.dead_share,
                     tilt_bias=cfg.drop.tilt_bias_deg, e_t=cfg.physics.e_t,
                     first_commit=None if c0 is None else dict(t=c0["t"] - tr, err_ms=c0.get("timing_err_pred_ms"),
                                                              fallback=c0.get("fallback"),
                                                              shift_ms=1000 * c0.get("shift_rad", 0) / des.omega,
                                                              n_frames=c0["n_frames"]),
                     flights=flights, impacts=at_imp))
json.dump(rows, open(sys.argv[2], "w"), indent=1)

# classify uncommitted flights that ended on the paddle or by the loss
cls = Counter()
for r in rows:
    for fl in r["flights"]:
        if fl["committed"] or fl["ended"] == "end":
            continue
        if fl["frames_by_deadline"] >= ctl.ARC_MIN:
            k = "had >=6 frames by the deadline: " + ("apex event came" if fl["apex_event_at"] is not None
                                                      else "no apex event") + \
                (", impact event came" if fl["impact_event_at"] is not None or fl["i"] == 0 else ", no impact event")
        elif fl["frames_by_deadline"] > 0:
            k = "1-5 frames by the deadline"
        else:
            k = "no frames by the deadline"
        cls[(fl["ended"], k)] += 1
for k, v in sorted(cls.items()):
    print(v, k)
