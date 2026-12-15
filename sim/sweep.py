"""Studies made of many runs: the timing band, the drop set, the reality-gap sweep and its parameter sets.

    .venv/bin/python -m sim.sweep band --strategy rhythm  # stroke timing band: first-impact timing error vs settling
    .venv/bin/python -m sim.sweep dropset [--n 50] [--stages 1 5]   # randomized drops at nominal reality
    .venv/bin/python -m sim.sweep tolerance [--n 50]      # pass rate vs injected impact-prediction error (time: rhythm)
    .venv/bin/python -m sim.sweep search [--n 50]         # pick the shared controller parameter set
    .venv/bin/python -m sim.sweep grid [--n 20] [--search-n 10]   # lag x e_n x curvature grid, parameter sets
                                                          # (mirror law: params/; rhythm: params/rhythm/)
    .venv/bin/python -m sim.sweep lookup --lag 0.045 --en 0.83 --rc 0 [--strategy rhythm]   # stored set for Saturday
    .venv/bin/python -m sim.sweep crosscheck              # impact law vs MuJoCo's own contact
    .venv/bin/python -m sim.sweep sensitivity [--n 200]   # which randomized factor shows up in failures
    .venv/bin/python -m sim.sweep slip [--n 50]           # grip slip: the face tips a little further every bounce
    .venv/bin/python -m sim.sweep release --strategy rhythm [--n 200]   # how closely a drop must be timed to the stroke
    .venv/bin/python -m sim.sweep tilt [--n 200]          # how level the face must be after grasping
    .venv/bin/python -m sim.sweep lagerr [--n 200]        # mirror law: error in the assumed lag, jitter, position error

Each study writes a new folder under sim/results/ with its config, the per-run summaries and a summary table.
Runs go out over a process pool (10 of the 12 cores by default; SIM_PROCS=n sets it).
"""

import argparse
import json
import math
import os
import time
from collections import Counter
from functools import partial
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from sim.config import RunConfig
from sim.run import add_config_args, config_from_args, new_result_dir, write_json
from sim.scene import SPEED_PROBE
from sim.world import SKIP_REASONS

PROCS = int(os.environ.get("SIM_PROCS", 10))


def _one(cfg_dict, logs=False):
    from sim.world import run_episode
    cfg = RunConfig.from_dict(cfg_dict)
    s, log = run_episode(cfg)
    s["timing_err_ms"] = [1000 * b["timing_err"] for b in log["bounces"] if b["timing_err"] is not None]
    s["apex_h"] = [a["h"] for a in log["apexes"]]
    return (s, log) if logs else s


def run_many(cfgs, procs=PROCS, logs=False):
    """Run summaries, in order; with logs=True, (summary, per-bounce log) pairs."""
    dicts = [c.to_dict() for c in cfgs]
    one = partial(_one, logs=logs)
    if procs <= 1 or len(dicts) == 1:
        return [one(d) for d in dicts]
    with Pool(procs) as pool:
        return pool.map(one, dicts, chunksize=1)


# ---- randomized drops (reality gap inside one sweep cell) ----------------------------------------------------------

def random_drop(base, rng, height=None):
    """One hand drop with the unknowns randomized around a cell's (lag, e_n, curvature)."""
    c = base.copy()
    r, a = 0.030 * math.sqrt(rng.random()), rng.uniform(0, 2 * math.pi)
    c.drop.dx, c.drop.dy = r * math.cos(a), r * math.sin(a)
    c.drop.height = rng.uniform(0.15, 0.45) if height is None else height
    c.drop.phase = rng.uniform(-math.pi, math.pi)
    c.drop.tilt_bias_deg = rng.uniform(-1, 1, 2).tolist()
    c.command.dead_share = rng.uniform(0.3, 0.8)
    c.physics.e_t = rng.uniform(0.6, 1.0)
    c.physics.cd = base.physics.cd * rng.uniform(0.8, 1.2)
    c.camera.latency = rng.uniform(0.010, 0.040)
    c.camera.noise = base.camera.noise * rng.uniform(0.7, 1.5)
    c.camera.calib_offset = rng.uniform(-0.005, 0.005, 3).tolist()
    ax = rng.normal(size=3)
    c.camera.calib_rotvec_deg = (ax / np.linalg.norm(ax) * rng.uniform(0, 0.5)).tolist()
    c.seed = int(rng.integers(2 ** 31))
    return c


def drop_set(base, n, seed):
    """n drops; release heights are stratified over 15-45 cm (one per equal slice, shuffled), so every set has a
    third of its drops below the 25 cm target apex (low-energy drops), however small n is."""
    rng = np.random.default_rng(seed)
    heights = 0.15 + 0.30 * (np.arange(n) + rng.random(n)) / n
    rng.shuffle(heights)
    return [random_drop(base, rng, float(h)) for h in heights]


def tally(summaries, cfgs, apex):
    """Pass rate, failure modes and envelope peaks over runs; the low-energy share is of drops released below apex."""
    n = len(summaries)
    passed = sum(s["pass"] for s in summaries)
    modes = Counter(s["failure"] for s in summaries if not s["pass"])
    env = [s["envelope"] for s in summaries]
    return {"n": n, "pass": passed, "pass_rate": passed / n if n else 0.0, "failures": dict(modes.most_common()),
            "survival_s_median": float(np.median([s["survival_s"] for s in summaries])),
            "low_energy_share": float(np.mean([c.drop.height < apex for c in cfgs])),
            "peak_tcp_speed": max(e["peak_tcp_speed"] for e in env),
            "peak_tcp_acc": max(e["peak_tcp_acc"] for e in env),
            "peak_elbow_speed": max(e["peak_elbow_speed"] for e in env),
            "envelope_violations": sum(e["violation"] for e in env),
            "clamps_runs": sum(s["clamps"] > 0 for s in summaries),
            "peak_grip_moment_Nm": max((s["grip"]["peak_moment_Nm"] for s in summaries if s.get("grip")), default=None),
            "min_margin": {k: min((e["min_margin"][k] for e in env if e["min_margin"][k] is not None), default=None)
                           for k in env[0]["min_margin"]},
            "speed_probe": speed_probe(env),
            "commitments": {group: commit_counts([s for s in summaries if keep(s)])
                            for group, keep in (("all", lambda s: True), ("failed", lambda s: not s["pass"]))}}


def speed_probe(env):
    """How often a TCP limit of SPEED_PROBE would bite: runs that exceed it, and the share of time above it."""
    share = [e["tcp_over_speed_probe_share"] for e in env]
    return {"limit_m_s": SPEED_PROBE, "runs_over": sum(e["peak_tcp_speed"] > SPEED_PROBE for e in env),
            "time_share_median": float(np.median(share)), "time_share_p90": float(np.percentile(share, 90)),
            "time_share_max": max(share)}


def commit_counts(summaries):
    """Flights, commitments and the ways a flight can go without one, summed over runs."""
    return {"flights": sum(s["bounces"] for s in summaries),
            "flights_uncommitted": sum(s["flights_uncommitted"] for s in summaries),
            "commits": sum(s["commits"] for s in summaries),
            "commits_tilt_clamped": sum(s["commits_tilt_clamped"] for s in summaries),
            "commit_skips": {r: sum(s["commit_skips"][r] for s in summaries) for r in SKIP_REASONS}}


def study_dropset(base, n, seed, label):
    """The drop set at one reality point. failed_runs.json keeps each failed run's config and full log (bounces,
    apexes, commitments, commit attempts that didn't commit), so a failure can be traced bounce by bounce."""
    cfgs = drop_set(base, n, seed)
    t0 = time.perf_counter()
    res, logs = zip(*run_many(cfgs, logs=True))
    tab = tally(res, cfgs, base.stroke.apex)
    tab["wall_s"] = time.perf_counter() - t0
    out = new_result_dir(label)
    base.save(out / "base_config.json")
    write_json(out / "runs.json", [{"drop": c.to_dict()["drop"], "command": c.to_dict()["command"],
                                    "physics": c.to_dict()["physics"], "camera": c.to_dict()["camera"],
                                    "seed": c.seed, "summary": s} for c, s in zip(cfgs, res)])
    write_json(out / "failed_runs.json", [dict(index=i, config=c.to_dict(), summary=s, **log)
                                          for i, (c, s, log) in enumerate(zip(cfgs, res, logs)) if not s["pass"]])
    write_json(out / "summary.json", tab)
    return out, tab, cfgs, list(res)


# ---- grip slip ------------------------------------------------------------------------------------------------------

SLIP_RATES = (0.0, 0.02, 0.05, 0.1, 0.2)     # face tip per impact, degrees, always the same way


def study_slip(base, n, seed, label, rates=SLIP_RATES, sd=0.02):
    """The same drop set at several grip-slip rates: does the controller keep up with a face that tips a little
    further every bounce? Each rate also gets a random tip of `sd` degrees per impact."""
    drops = drop_set(base, n, seed)
    jobs = []
    for r in rates:
        for d in drops:
            c = d.copy()
            c.drop.slip_deg_per_hit, c.drop.slip_sd_deg = r, (sd if r else 0.0)
            jobs.append(c)
    t0 = time.perf_counter()
    res = run_many(jobs)
    rows = []
    for i, r in enumerate(rates):
        part = res[i * n:(i + 1) * n]
        tab = tally(part, jobs[i * n:(i + 1) * n], base.stroke.apex)
        tab["slip_deg_per_hit"] = r
        tab["slip_sd_deg"] = sd if r else 0.0
        tab["slip_tilt_end_deg_median"] = float(np.median([s["grip"]["slip_tilt_end_deg"] for s in part]))
        rows.append(tab)
    out = new_result_dir(label)
    base.save(out / "base_config.json")
    write_json(out / "summary.json", {"n": n, "rows": rows, "wall_s": time.perf_counter() - t0})
    return out, rows


# ---- lab protocol: release timing and face tilt --------------------------------------------------------------------

RELEASE_SIGMAS = (0.0, 0.030, 0.060, 0.100)    # s, sd of the release time around the on-time moment
CUE_HEIGHTS = (0.22, 0.28)                       # m, release heights for the cued variant
CUE_FOR = 0.25                                   # m, the height the cue is timed for
TILT_LIMITS = (0.0, 0.25, 0.5, 1.0)              # deg per axis; the drop set draws the TCP tilt bias within +/-1
WITHIN = 0.05                                    # a row "matches" when its pass rate is within 5 points


def release_jobs(base, n, seed):
    """Rows of the release-timing study, keyed (variant, sigma); sigma None is today's uniform release phase.
    'own height': the nominal drop set, each drop released on time for its own height plus a Gaussian error.
    'cue for 25 cm': the same drops released from 22-28 cm on a cue timed for 25 cm (so no low drop).
    One error draw per drop, scaled by sigma, so the rows differ only in the release timing."""
    drops = drop_set(base, n, seed)
    rng = np.random.default_rng(seed + 1)
    z = rng.normal(size=n)
    h_cued = rng.uniform(*CUE_HEIGHTS, n)
    rows = {("own height", None): drops}
    for variant in ("own height", "cue for 25 cm"):
        for sig in RELEASE_SIGMAS:
            row = []
            for d, zi, h in zip(drops, z, h_cued):
                c = d.copy()
                c.drop.phase, c.drop.release_err = None, float(sig * zi)
                if variant == "cue for 25 cm":
                    c.drop.height, c.drop.cue_height = float(h), CUE_FOR
                row.append(c)
            rows[(variant, sig)] = row
    return rows


def tilt_jobs(base, n, seed):
    """Rows of the face-tilt study, keyed by the tilt limit per axis: the nominal drop set with each drop's drawn
    TCP tilt bias (within +/-1 deg) scaled to the limit, nothing else changed."""
    drops = drop_set(base, n, seed)
    rows = {}
    for lim in TILT_LIMITS:
        row = []
        for d in drops:
            c = d.copy()
            c.drop.tilt_bias_deg = [lim * b for b in d.drop.tilt_bias_deg]
            row.append(c)
        rows[lim] = row
    return rows


def run_rows(base, rows):
    """Run every row's drops in one pool. -> {key: (tally, summaries)}."""
    keys = list(rows)
    res = run_many([c for k in keys for c in rows[k]])
    out, i = {}, 0
    for k in keys:
        part = res[i:i + len(rows[k])]
        out[k] = (tally(part, rows[k], base.stroke.apex), part)
        i += len(rows[k])
    return out


def largest_matching(rates, ref):
    """Largest key (in ascending order) up to which every row's pass rate stays within WITHIN of ref."""
    best = None
    for k in sorted(rates):
        if rates[k] < ref - WITHIN:
            break
        best = k
    return best


def study_release(base, n, seed, label):
    t0 = time.perf_counter()
    done = run_rows(base, release_jobs(base, n, seed))
    table = []
    for (variant, sig), (tab, part) in done.items():
        errs = [abs(s["first_timing_err_ms"]) for s in part if s["first_timing_err_ms"] is not None]
        tab.update(variant=variant, release_sigma_ms=None if sig is None else 1000 * sig,
                   first_impact_abs_err_ms_median=float(np.median(errs)) if errs else None)
        table.append(tab)
    limit = {}
    for variant in ("own height", "cue for 25 cm"):
        rates = {r["release_sigma_ms"]: r["pass_rate"] for r in table
                 if r["variant"] == variant and r["release_sigma_ms"] is not None}
        limit[variant] = largest_matching(rates, rates[0.0])
    out = new_result_dir(label)
    base.save(out / "base_config.json")
    summary = {"n": n, "seed": seed, "rows": table, "largest_sigma_ms_within_5_points_of_on_time": limit,
               "note": "the cued variant releases from 22-28 cm only: it leaves out the low (15 cm) drop",
               "wall_s": time.perf_counter() - t0}
    write_json(out / "summary.json", summary)
    return out, summary


def study_tilt(base, n, seed, label):
    t0 = time.perf_counter()
    done = run_rows(base, tilt_jobs(base, n, seed))
    table = []
    for lim, (tab, _) in done.items():
        tab["tilt_limit_deg"] = lim
        table.append(tab)
    rates = {r["tilt_limit_deg"]: r["pass_rate"] for r in table}
    out = new_result_dir(label)
    base.save(out / "base_config.json")
    summary = {"n": n, "seed": seed, "rows": table, "threshold_deg": largest_matching(rates, rates[0.0]),
               "rule": "largest tilt limit whose pass rate (and every smaller limit's) is within 5 points of 0 deg",
               "wall_s": time.perf_counter() - t0}
    write_json(out / "summary.json", summary)
    return out, summary


# ---- mirror law: error in the assumed lag, the tracking gate, where runs fail, the turn at contact ------------------

LAG_ERRS = (-0.020, -0.010, -0.005, 0.0, 0.005, 0.010, 0.020)   # s, assumed lag minus the true lag
JITTER_HIGH = 0.010                       # s, dead-time jitter of the jitter row (default 2 ms)
POS_ERRS = (0.010, 0.020)                 # m, error of each commitment's predicted impact point


def lagerr_jobs(base, n, seed):
    """Rows of the lag-error study, keyed (factor, value): the nominal drop set with the mirror's assumed lag off by
    each LAG_ERRS value; with the dead-time jitter at JITTER_HIGH; and with each sideways commitment's predicted
    impact point off by each POS_ERRS value (random direction). A row differs from the ("lag_err", 0.0) row only
    in its factor."""
    drops = drop_set(base, n, seed)
    rows = {}

    def row(key, section, field, value):
        cfgs = []
        for d in drops:
            c = d.copy()
            setattr(getattr(c, section), field, value)
            cfgs.append(c)
        rows[key] = cfgs
    for e in LAG_ERRS:
        row(("lag_err", e), "mirror", "lag_err", e)
    row(("jitter", JITTER_HIGH), "command", "jitter", JITTER_HIGH)
    for x in POS_ERRS:
        row(("pos_err", x), "controller", "pred_err_x", x)
    return rows


def where_lost(summaries, cfgs):
    """Failed runs lost at the first bounce after the drop (at most one impact), and the others lost within two
    flights of one the camera can't see at all: an apex under g (w/2)^2 / 2, w the contact window (3.5 cm for
    168 ms), puts the whole flight inside the window."""
    first = after_hidden = 0
    for s, c in zip(summaries, cfgs):
        if s["pass"]:
            continue
        h_hidden = c.physics.g * (c.camera.dropout_window / 2) ** 2 / 2
        if s["bounces"] <= 1:
            first += 1
        elif any(h < h_hidden for h in s["apex_h"][-2:]):
            after_hidden += 1
    return {"lost_at_first_bounce": first, "lost_after_hidden_low_flight": after_hidden}


def contact_stats(summaries):
    """The paddle's turn at contacts over runs (see world.contact_motion), m/s^2 and ticks."""
    cs = [s["contact"] for s in summaries if s.get("contact")]
    if not cs:
        return None
    col = lambda k: np.array([c[k] for c in cs if c[k] is not None], float)
    return {"cmd_acc_peak_near_median": float(np.median(col("cmd_acc_peak_near"))),
            "cmd_acc_peak_near_max": float(col("cmd_acc_peak_near").max()),
            "act_acc_peak_near_median": float(np.median(col("act_acc_peak_near"))),
            "act_acc_peak_near_max": float(col("act_acc_peak_near").max()),
            "act_acc_peak_away_median": float(np.median(col("act_acc_peak_away"))),
            "runs_clamped_near_contact": int(sum(c["clamp_ticks_near"] > 0 for c in cs)),
            "runs_clamped_away": int(sum(c["clamp_ticks_away"] > 0 for c in cs)),
            "clamp_ticks_near": int(sum(c["clamp_ticks_near"] for c in cs)),
            "clamp_ticks_away": int(sum(c["clamp_ticks_away"] for c in cs))}


def study_lagerr(base, n, seed, label):
    t0 = time.perf_counter()
    rows = lagerr_jobs(base, n, seed)
    done = run_rows(base, rows)
    table = []
    for (factor, value), (tab, part) in done.items():
        tab.update(factor=factor, value=value, **where_lost(part, rows[(factor, value)]), contact=contact_stats(part))
        table.append(tab)
    lag = {r["value"]: r["pass_rate"] for r in table if r["factor"] == "lag_err"}
    ref = lag[0.0]
    pos = {0.0: ref, **{r["value"]: r["pass_rate"] for r in table if r["factor"] == "pos_err"}}
    longer = largest_matching({v: p for v, p in lag.items() if v >= 0}, ref)
    shorter = largest_matching({-v: p for v, p in lag.items() if v <= 0}, ref)
    out = new_result_dir(label)
    base.save(out / "base_config.json")
    summary = {"n": n, "seed": seed, "rows": table,
               "lag_err_within_5_points_ms": {"assumed_longer": 1000 * longer, "assumed_shorter": 1000 * shorter},
               "pos_err_within_5_points_mm": 1000 * largest_matching(pos, ref),
               "rule": "largest error up to which every row's pass rate stays within 5 points of the 0 ms row",
               "wall_s": time.perf_counter() - t0}
    write_json(out / "summary.json", summary)
    return out, summary


# ---- timing band of the open-loop stroke ---------------------------------------------------------------------------

def study_band(base, n_phase, label):
    """Drop at the designed phase shifted by a range of offsets; first-impact timing error vs settling."""
    from sim.impact import drag_coeff
    from sim.stroke import fall_time
    from sim.world import stroke_design
    des = stroke_design(base)
    ph = base.physics
    kd = drag_coeff(ph.cd, ph.rho, ph.ball_r) / ph.ball_mass
    ph0 = des.theta - des.omega * fall_time(base.drop.height - des.z_impact, ph.g, kd)   # lands on time
    offs = np.linspace(-math.pi, math.pi, n_phase, endpoint=False)
    cfgs = []
    for o in offs:
        c = base.copy()
        c.drop.phase = float(math.remainder(ph0 + o, 2 * math.pi))
        cfgs.append(c)
    res = run_many(cfgs)
    rows = [{"offset_ms": 1000 * o / des.omega, "first_timing_err_ms": s["first_timing_err_ms"], "pass": s["pass"],
             "failure": s["failure"], "survival_s": s["survival_s"],
             "apex_last3s_mean": s["apex_last3s"]["mean"]} for o, s in zip(offs, res)]
    ok = sorted(r["first_timing_err_ms"] for r in rows if r["pass"] and r["first_timing_err_ms"] is not None)
    band = contiguous_band([(r["first_timing_err_ms"], r["pass"]) for r in rows
                            if r["first_timing_err_ms"] is not None])
    out = new_result_dir(label)
    base.save(out / "base_config.json")
    tab = {"band_ms": band, "n": len(rows), "passed": len(ok), "period_ms": 1000 * des.period, "rows": rows}
    write_json(out / "summary.json", tab)
    return out, tab


# ---- prediction-error tolerance (the tracking accuracy gate) -------------------------------------------------------

TOL_DT = (0.005, 0.010, 0.020, 0.040)        # s
TOL_DX = (0.005, 0.010, 0.020)               # m
TOL_COMMIT = (0.0, 0.04, 0.08)               # commit delay after the apex event, s


def study_tolerance(base, n, seed, label):
    """Pass rate of the same drop set with each commitment's impact prediction off by +/-dt or by dx. Only the
    rhythm's timing trim reads the committed impact time, so the mirror law gets no dt rows: its timing tolerance is
    the lag-error study's."""
    drops = drop_set(base, n, seed)
    errors = (("none", (0.0,)), ("dt", TOL_DT), ("dx", TOL_DX))
    if base.strategy != "rhythm":
        errors = tuple(e for e in errors if e[0] != "dt")
    jobs, keys = [], []
    for cd in TOL_COMMIT:
        for kind, vals in errors:
            for v in vals:
                for c in drops:
                    c2 = c.copy()
                    c2.controller.commit_delay = cd
                    c2.controller.pred_err_t = v if kind == "dt" else 0.0
                    c2.controller.pred_err_x = v if kind == "dx" else 0.0
                    jobs.append(c2)
                    keys.append((cd, kind, v))
    t0 = time.perf_counter()
    res = run_many(jobs)
    rows = {}
    for k, s in zip(keys, res):
        rows.setdefault(k, []).append(s)
    table = []
    for (cd, kind, v), ss in rows.items():
        table.append({"commit_delay_s": cd, "error": kind, "value": v, "pass_rate": float(np.mean([s["pass"] for s in ss])),
                      "commit_frames_median": float(np.median([s["commit_frames_median"] or 0 for s in ss])),
                      "commit_lead_ms_median": float(np.median([s["commit_lead_ms_median"] or 0 for s in ss]))})
    tol = {}
    for cd in TOL_COMMIT:
        ref = next(r["pass_rate"] for r in table if r["commit_delay_s"] == cd and r["error"] == "none")
        for kind, _ in errors[1:]:
            ok = [r["value"] for r in table if r["commit_delay_s"] == cd and r["error"] == kind
                  and r["pass_rate"] >= ref - 0.05]
            tol[f"{cd}:{kind}"] = max(ok) if ok else 0.0
    out = new_result_dir(label)
    base.save(out / "base_config.json")
    summary = {"n": n, "seed": seed, "table": table, "tolerance": tol,
               "rule": "largest error whose pass rate stays within 5 points of the same drops without error",
               "wall_s": time.perf_counter() - t0}
    write_json(out / "summary.json", summary)
    return out, summary


# ---- the reality-gap grid and its parameter sets ------------------------------------------------------------------

GRID_LAG = (0.010, 0.020, 0.030, 0.040, 0.060, 0.080, 0.100, 0.120)
GRID_EN = (0.75, 0.80, 0.85, 0.90, 0.92)
GRID_RC = (None, 2.0, 1.0, 0.6)
PASS_CELL = 0.95
PARAMS_DIR = Path(__file__).resolve().parent / "params"
# candidate parameter sets per strategy: the defaults, then one parameter moved at a time (the mirror law has no
# stroke to shape and no timing trim, so the rhythm's a_impact and timing_band don't apply to it)
CANDIDATES = {
    "rhythm": [{},
               {"a_impact": -3.0}, {"a_impact": -7.0},
               {"commit_delay": 0.03},
               {"tilt_max_deg": 4.0}, {"tilt_max_deg": 8.0},
               {"timing_band": 0.015}, {"timing_band": 0.060}],
    "mirror": [{},
               {"commit_delay": 0.03},
               {"tilt_max_deg": 4.0}, {"tilt_max_deg": 8.0}],
}


def params_of(cfg):
    """The searchable controller parameters of a config's strategy (the rhythm's a_impact is in the stroke config)."""
    keys = sorted({k for cand in CANDIDATES[cfg.strategy] for k in cand})
    return {k: cfg.stroke.a_impact if k == "a_impact" else getattr(cfg.controller, k) for k in keys}


def strategy_dir(strategy):
    """Where a strategy's parameter sets are stored: the mirror law's in params/, the rhythm's in params/rhythm/
    (UR5e). The UR5e's mirror sets, from before the UR10e, were moved to params/ur5e/."""
    return PARAMS_DIR / "rhythm" if strategy == "rhythm" else PARAMS_DIR


def with_params(cfg, params):
    from sim.run import apply_params
    c = cfg.copy()
    apply_params(c, params)
    return c


def cell_config(base, lag, en, rc):
    c = base.copy()
    c.command.lag, c.physics.e_n, c.physics.paddle_rc = lag, en, rc
    return c


def cell_name(lag, en, rc):
    return f"lag{round(lag * 1000):03d}_en{round(en * 100):03d}_rc{'flat' if rc is None else f'{rc:.1f}'}"


def cell_seed(lag, en, rc):
    """Seeds of the swept curvatures stay as the recorded grids used them; any other curvature gets its own."""
    base = round(lag * 1000) * 10000 + round(en * 100) * 10
    if rc is None or rc in GRID_RC:
        return base + (0 if rc is None else GRID_RC.index(rc))
    return base * 1000 + round(rc * 100)


def study_search(base, cells, n, label):
    """Run every candidate parameter set on the same drops of each given cell; rank by mean pass rate."""
    candidates = CANDIDATES[base.strategy]
    jobs, keys = [], []
    for cell in cells:
        drops = drop_set(cell_config(base, *cell), n, cell_seed(*cell))
        for i, cand in enumerate(candidates):
            for d in drops:
                jobs.append(with_params(d, cand))
                keys.append((cell, i))
    res = run_many(jobs)
    rate = {}
    for k, s in zip(keys, res):
        rate.setdefault(k, []).append(s["pass"])
    rows = [{"candidate": cand, "params": params_of(with_params(base, cand)),
             "pass_rate_by_cell": {cell_name(*cell): float(np.mean(rate[(cell, i)])) for cell in cells},
             "pass_rate_mean": float(np.mean([np.mean(rate[(cell, i)]) for cell in cells]))}
            for i, cand in enumerate(candidates)]
    rows.sort(key=lambda r: -r["pass_rate_mean"])
    out = new_result_dir(label)
    base.save(out / "base_config.json")
    write_json(out / "summary.json", {"n": n, "cells": [cell_name(*c) for c in cells], "ranking": rows})
    return out, rows


def study_grid(base, n, search_n, label, lags=GRID_LAG, ens=GRID_EN, rcs=GRID_RC):
    """Every cell with the shared parameter set; failing cells then try the candidate sets on their own drops
    (search_n of them), and the best set is re-checked on the cell's full drop set before it is stored."""
    t0 = time.perf_counter()
    cells = [(lag, en, rc) for lag in lags for en in ens for rc in rcs]
    drops = {cell: drop_set(cell_config(base, *cell), n, cell_seed(*cell)) for cell in cells}
    jobs = [d for cell in cells for d in drops[cell]]
    res = run_many(jobs)
    by_cell = {cell: res[i * n:(i + 1) * n] for i, cell in enumerate(cells)}
    table = {}
    for cell in cells:
        tab = tally(by_cell[cell], drops[cell], base.stroke.apex)
        tab["params"] = params_of(base)
        tab["shared_set"] = True
        table[cell] = tab
    failing = [c for c in cells if table[c]["pass_rate"] < PASS_CELL]
    cands = CANDIDATES[base.strategy]
    if failing and search_n:
        jobs, keys = [], []
        for cell in failing:
            sub = drops[cell][:search_n]
            for i, cand in enumerate(cands[1:], 1):
                for d in sub:
                    jobs.append(with_params(d, cand))
                    keys.append((cell, i))
        res = run_many(jobs)
        rate = {}
        for k, s in zip(keys, res):
            rate.setdefault(k, []).append(s["pass"])
        best = {}
        for cell in failing:
            base_rate = float(np.mean([s["pass"] for s in by_cell[cell][:search_n]]))
            i_best = max(range(1, len(cands)), key=lambda i: np.mean(rate[(cell, i)]))
            if np.mean(rate[(cell, i_best)]) > base_rate:
                best[cell] = i_best
        jobs = [with_params(d, cands[best[cell]]) for cell in best for d in drops[cell]]
        res = run_many(jobs) if jobs else []
        for j, cell in enumerate(best):
            tab = tally(res[j * n:(j + 1) * n], drops[cell], base.stroke.apex)
            if tab["pass_rate"] > table[cell]["pass_rate"]:
                tab["params"] = params_of(with_params(base, cands[best[cell]]))
                tab["shared_set"] = False
                tab["shared_set_pass_rate"] = table[cell]["pass_rate"]
                table[cell] = tab
    out = new_result_dir(label)
    base.save(out / "base_config.json")
    rows = [dict(cell=cell_name(*c), lag=c[0], e_n=c[1], rc=c[2], **table[c]) for c in cells]
    summary = {"n": n, "search_n": search_n, "pass_cell": PASS_CELL, "cells": rows,
               "cells_passing": sum(r["pass_rate"] >= PASS_CELL for r in rows), "cells_total": len(rows),
               "wall_s": time.perf_counter() - t0}
    write_json(out / "summary.json", summary)
    store_params(rows, base, out)
    return out, summary


def store_params(rows, base, source):
    """One parameter file per cell in the strategy's folder (replaces the previous sweep's file for that cell)."""
    folder = strategy_dir(base.strategy)
    folder.mkdir(parents=True, exist_ok=True)
    for r in rows:
        write_json(folder / f"{r['cell']}.json",
                   {"cell": {"lag": r["lag"], "e_n": r["e_n"], "rc": r["rc"]}, "controller": r["params"],
                    "strategy": base.strategy, "arm": base.physics.arm, "stages": base.stages(), "pass_rate": r["pass_rate"], "drops": r["n"],
                    "failures": r["failures"], "shared_set": r["shared_set"], "source": str(source)})


def lookup(lag, en, rc, params_dir=PARAMS_DIR):
    """Stored parameter set for a measured lag and e_n on the built paddle's curvature (None = flat): the nearest
    stored cell of that curvature. Refuses a point outside the swept range."""
    files = [json.loads(f.read_text()) for f in sorted(Path(params_dir).glob("*.json"))]
    same = [f for f in files if f["cell"]["rc"] == rc]
    if not same:
        raise ValueError(f"no stored parameter sets for paddle curvature {rc!r}; swept: "
                         f"{sorted({str(f['cell']['rc']) for f in files})}")
    lags = [f["cell"]["lag"] for f in same]
    ens = [f["cell"]["e_n"] for f in same]
    if not (min(lags) <= lag <= max(lags)) or not (min(ens) <= en <= max(ens)):
        raise ValueError(f"lag {lag * 1000:.0f} ms / e_n {en:.2f} is outside the swept range "
                         f"({min(lags) * 1000:.0f}-{max(lags) * 1000:.0f} ms, e_n {min(ens):.2f}-{max(ens):.2f})")
    # distance in grid units: lag steps of 10 ms count like e_n steps of 0.05
    return min(same, key=lambda f: abs(f["cell"]["lag"] - lag) / 0.010 + abs(f["cell"]["e_n"] - en) / 0.05)


# ---- cross-check of the impact law against MuJoCo's own contact ---------------------------------------------------

XC_XML = """
<mujoco>
  <option timestep="{dt}" gravity="0 0 -9.81"/>
  <worldbody>
    <body name="paddle">
      <joint name="lift" type="slide" axis="0 0 1"/>
      <geom name="paddle" type="cylinder" size="0.075 0.004" pos="0 0 -0.004" mass="100" condim="1"/>
      <site name="face" pos="0 0 0"/>
    </body>
    <body name="ball" pos="0 0 1">
      <freejoint/>
      <geom name="ball" type="sphere" size="0.02" mass="0.0027" condim="1" priority="1" solref="{k} {b}" solimp="0.95 0.95 0.001"/>
    </body>
  </worldbody>
</mujoco>"""


def xc_apexes(mode, e_n, paddle_z, h0, n_bounces, k=-1e6, b=-100.0, dt=0.0005, t_max=4.0):
    """Apex heights (ball bottom above the paddle's mean height) after each of the first n_bounces, with the paddle
    driven by paddle_z(t) -> (z, vz). mode 'contact': MuJoCo direct-form contact (solref k, b); 'law': contacts
    off and impact.collide. No drag in either."""
    import mujoco
    from sim.impact import collide
    m = mujoco.MjModel.from_xml_string(XC_XML.format(dt=dt, k=k, b=b))
    if mode == "law":
        m.geom_contype[:] = 0
        m.geom_conaffinity[:] = 0
    d = mujoco.MjData(m)
    d.qpos[1:4] = [0, 0, paddle_z(0.0)[0] + h0 + 0.02]
    face, R = m.site("face").id, np.eye(3)
    apexes, rising, top = [], False, None
    t = 0.0
    while t < t_max and len(apexes) < n_bounces:
        z, vz = paddle_z(t)
        d.qpos[0], d.qvel[0] = z, vz
        if mode == "law":
            mujoco.mj_step1(m, d)
            hit = collide(d.qpos[1:4].copy(), d.qvel[1:4].copy(), d.site_xpos[face].copy(), R,
                          np.array([0, 0, vz]), np.zeros(3), None, 0.02, 0.075, e_n, 1.0)
            if hit is not None:
                d.qpos[1:4], d.qvel[1:4] = hit[0], hit[1]
            mujoco.mj_step2(m, d)
        else:
            mujoco.mj_step(m, d)
        t += dt
        vb = d.qvel[3]
        if vb > 0.05:
            rising = True
        if rising and vb <= 0:
            rising = False
            apexes.append(float(d.qpos[3]) - 0.02)
    return apexes


def calibrate_solref_b(e_n, h0=0.30, k=-1e6, dt=0.0005):
    """Damping b of the direct-form solref (k, b) that gives restitution e_n on a still paddle (first bounce)."""
    still = lambda t: (0.0, 0.0)
    lo, hi = -2000.0, -1.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        e = math.sqrt(xc_apexes("contact", e_n, still, h0, 1, k, mid, dt)[0] / h0)
        if e > e_n:
            hi = mid            # too bouncy: more damping (more negative b)
        else:
            lo = mid
    return 0.5 * (lo + hi)


def crosscheck(e_n=0.85, h0=0.30, n_bounces=5, dt=0.0005, k=-1e6):
    """Apex sequences from the impact law and from calibrated MuJoCo contact, on a still and a moving paddle."""
    from sim.stroke import design
    b = calibrate_solref_b(e_n, h0, k, dt)
    still = lambda t: (0.0, 0.0)
    des = design(0.25, e_n, -9.81 / 2, cd=0.0)
    t_fall = math.sqrt(2 * (h0 - des.z_impact) / 9.81)          # drop lands on the designed impact phase
    ph0 = des.theta - des.omega * t_fall
    moving = lambda t: (des.amp * math.sin(des.omega * t + ph0), des.amp * des.omega * math.cos(des.omega * t + ph0))
    rows = {"dt": dt, "solref": [k, b]}
    for name, pz in (("still", still), ("moving", moving)):
        law = xc_apexes("law", e_n, pz, h0, n_bounces, dt=dt)
        con = xc_apexes("contact", e_n, pz, h0, n_bounces, k, b, dt)
        rows[name] = {"law_apex_m": law, "contact_apex_m": con,
                      "max_rel_diff": max(abs(c - a) / a for a, c in zip(law, con))}
    return rows


def study_crosscheck(label, e_n=0.85, h0=0.30, n_bounces=5):
    out = new_result_dir(label)
    summary = {"e_n": e_n, "h0": h0, "runs": [crosscheck(e_n, h0, n_bounces, dt) for dt in (0.0005, 0.0001)]}
    write_json(out / "summary.json", summary)
    return out, summary


# ---- sensitivity: which randomized factor shows up in failures -----------------------------------------------------

FACTORS = {
    "release height (m)": lambda c, b: c.drop.height,
    "release offset (m)": lambda c, b: math.hypot(c.drop.dx, c.drop.dy),
    "release phase error (rad)": lambda c, b: abs(math.remainder(c.drop.phase - b, 2 * math.pi)),
    "TCP tilt bias (deg)": lambda c, b: math.hypot(*c.drop.tilt_bias_deg),
    "dead-time share": lambda c, b: c.command.dead_share,
    "e_t": lambda c, b: c.physics.e_t,
    "Cd": lambda c, b: c.physics.cd,
    "camera latency (s)": lambda c, b: c.camera.latency,
    "camera noise (m)": lambda c, b: c.camera.noise,
    "calibration offset (m)": lambda c, b: float(np.linalg.norm(c.camera.calib_offset)),
    "calibration rotation (deg)": lambda c, b: float(np.linalg.norm(c.camera.calib_rotvec_deg)),
}
RHYTHM_ONLY = {"release phase error (rad)"}     # the mirror law has no stroke phase for a drop to match


def study_sensitivity(base, n, seed, label):
    """Failure rate in the lowest and highest third of each randomized factor over one large drop set."""
    from sim.impact import drag_coeff
    from sim.stroke import fall_time
    from sim.world import stroke_design
    drops = drop_set(base, n, seed)
    res = run_many(drops)
    fail = np.array([not s["pass"] for s in res])
    des = stroke_design(base)
    ph = base.physics
    kd = drag_coeff(ph.cd, ph.rho, ph.ball_r) / ph.ball_mass
    rows = []
    for name, f in FACTORS.items():
        if base.strategy != "rhythm" and name in RHYTHM_ONLY:
            continue
        # the release phase that lands on time depends on the drop height
        ref = [des.theta - des.omega * fall_time(c.drop.height - des.z_impact, ph.g, kd) for c in drops]
        x = np.array([f(c, r) for c, r in zip(drops, ref)])
        lo, hi = np.quantile(x, [1 / 3, 2 / 3])
        f_lo, f_hi = float(fail[x <= lo].mean()), float(fail[x >= hi].mean())
        rows.append({"factor": name, "fail_rate_low_third": f_lo, "fail_rate_high_third": f_hi,
                     "difference": f_hi - f_lo, "range": [float(x.min()), float(x.max())]})
    rows.sort(key=lambda r: -abs(r["difference"]))
    out = new_result_dir(label)
    base.save(out / "base_config.json")
    summary = {"n": n, "seed": seed, "pass_rate": float(1 - fail.mean()),
               "failures": dict(Counter(s["failure"] for s in res if not s["pass"])), "factors": rows}
    write_json(out / "summary.json", summary)
    return out, summary


def contiguous_band(pairs):
    """Widest run of passing timing errors that contains the passing error nearest 0. -> [lo, hi] ms or None."""
    pairs = sorted(pairs)
    if not any(p for _, p in pairs):
        return None
    i0 = min((i for i, (_, p) in enumerate(pairs) if p), key=lambda i: abs(pairs[i][0]))
    lo = hi = i0
    while lo > 0 and pairs[lo - 1][1]:
        lo -= 1
    while hi < len(pairs) - 1 and pairs[hi + 1][1]:
        hi += 1
    return [pairs[lo][0], pairs[hi][0]]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("study", choices=("band", "dropset", "tolerance", "search", "grid", "lookup", "crosscheck",
                                          "sensitivity", "slip", "release", "tilt", "lagerr"))
    ap.add_argument("--n", type=int, default=50)
    ap.add_argument("--search-n", type=int, default=10, help="grid: drops per candidate in a failing cell")
    ap.add_argument("--grid-lags", type=float, nargs="+", help="grid: only these lags, s")
    ap.add_argument("--grid-rcs", type=float, nargs="+", help="grid: only these curvatures, m (0 = flat)")
    ap.add_argument("--label")
    add_config_args(ap)
    a = ap.parse_args()
    base = config_from_args(a)
    if a.study in ("band", "release") and base.strategy != "rhythm":
        ap.error(f"{a.study} times the drop to the rhythm's stroke; add --strategy rhythm")
    if a.study == "band":
        out, tab = study_band(base, a.n, a.label or "band")
        print(json.dumps({k: v for k, v in tab.items() if k != "rows"}, indent=1))
        for r in sorted(tab["rows"], key=lambda r: r["first_timing_err_ms"] or 0):
            print(f"  first impact {r['first_timing_err_ms']:+7.1f} ms  pass {r['pass']!s:5}  "
                  f"{r['failure'] or '':16s} survived {r['survival_s']:5.2f} s")
    elif a.study == "crosscheck":
        out, tab = study_crosscheck(a.label or "crosscheck")
        for r in tab["runs"]:
            for name in ("still", "moving"):
                print(f"dt {r['dt'] * 1000:.1f} ms {name:6s} law {np.round(r[name]['law_apex_m'], 4).tolist()}  "
                      f"contact {np.round(r[name]['contact_apex_m'], 4).tolist()}  max diff "
                      f"{100 * r[name]['max_rel_diff']:.1f}%")
    elif a.study == "sensitivity":
        out, tab = study_sensitivity(base, a.n, a.seed or 0, a.label or "sensitivity")
        print(f"pass rate {tab['pass_rate']:.2f}, failures {tab['failures']}")
        for r in tab["factors"]:
            print(f"  {r['factor']:28s} fail low third {r['fail_rate_low_third']:.2f}  high third "
                  f"{r['fail_rate_high_third']:.2f}  diff {r['difference']:+.2f}")
    elif a.study == "slip":
        out, rows = study_slip(base, a.n, a.seed or 0, a.label or "slip")
        for r in rows:
            print(f"  slip {r['slip_deg_per_hit']:.2f} deg/hit  pass {r['pass_rate']:.2f}  tilt at end (median) "
                  f"{r['slip_tilt_end_deg_median']:.1f} deg  failures {r['failures']}")
    elif a.study == "release":
        out, tab = study_release(base, a.n, a.seed or 0, a.label or "release")
        for r in tab["rows"]:
            sig = "uniform phase" if r["release_sigma_ms"] is None else f"sd {r['release_sigma_ms']:3.0f} ms"
            print(f"  {r['variant']:14s} {sig:14s} pass {r['pass_rate']:.3f}  first impact |err| median "
                  f"{r['first_impact_abs_err_ms_median']:5.1f} ms  failures {r['failures']}")
        print("largest sd within 5 points of on time:", tab["largest_sigma_ms_within_5_points_of_on_time"])
    elif a.study == "tilt":
        out, tab = study_tilt(base, a.n, a.seed or 0, a.label or "tilt")
        for r in tab["rows"]:
            print(f"  tilt limit {r['tilt_limit_deg']:.2f} deg  pass {r['pass_rate']:.3f}  failures {r['failures']}")
        print("threshold:", tab["threshold_deg"], "deg")
    elif a.study == "lagerr":
        out, tab = study_lagerr(base, a.n, a.seed or 0, a.label or "lagerr")
        for r in tab["rows"]:
            c = r["contact"] or {}
            print(f"  {r['factor']:8s} {r['value']:+.3f}  pass {r['pass_rate']:.3f}  failures {r['failures']}  "
                  f"lost at 1st bounce {r['lost_at_first_bounce']}, "
                  f"after hidden low {r['lost_after_hidden_low_flight']}  | clamped near contact "
                  f"{c.get('runs_clamped_near_contact')} runs, away {c.get('runs_clamped_away')}")
        print("lag error within 5 points (ms):", tab["lag_err_within_5_points_ms"],
              "| position error within 5 points (mm):", tab["pos_err_within_5_points_mm"])
    elif a.study == "lookup":
        rc = a.rc or None
        f = lookup(a.lag, a.en, rc, strategy_dir(base.strategy))
        print(json.dumps(f, indent=1))
        return
    elif a.study == "search":
        cells = [(0.040, 0.85, None), (0.010, 0.75, None), (0.120, 0.92, None), (0.080, 0.80, 1.0)]
        out, rows = study_search(base, cells, a.n, a.label or "search")
        for r in rows:
            print(f"  {r['pass_rate_mean']:.2f}  {r['candidate']}  {r['pass_rate_by_cell']}")
    elif a.study == "grid":
        lags = tuple(a.grid_lags) if a.grid_lags else GRID_LAG
        rcs = tuple(r or None for r in a.grid_rcs) if a.grid_rcs else GRID_RC
        out, summary = study_grid(base, a.n, a.search_n, a.label or "grid", lags=lags, rcs=rcs)
        print(f"cells passing: {summary['cells_passing']} / {summary['cells_total']}, {summary['wall_s']:.0f} s")
    elif a.study == "tolerance":
        out, tab = study_tolerance(base, a.n, a.seed or 0, a.label or "tolerance")
        for r in tab["table"]:
            print(f"  commit +{1000 * r['commit_delay_s']:3.0f} ms  {r['error']:4s} {r['value']:.3f}  pass "
                  f"{r['pass_rate']:.2f}  frames {r['commit_frames_median']:.0f}  lead {r['commit_lead_ms_median']:.0f} ms")
        print(json.dumps(tab["tolerance"], indent=1))
    else:
        out, tab, _, _ = study_dropset(base, a.n, a.seed or 0, a.label or "dropset")
        print(json.dumps(tab, indent=1))
    print(out)


if __name__ == "__main__":
    main()
