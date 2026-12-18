"""Studies made of many simulated episodes. Every study runs the same randomized drop set (drop_set), so their
pass rates compare directly.

    .venv/bin/python -m bouncer sweep dropset [--n 200] [--set PATH=VALUE ...]   # the standard drop set
    .venv/bin/python -m bouncer sweep dropset --baseline results/<regression folder>
                                                     # ... and every drop's record compared with that folder's
    .venv/bin/python -m bouncer sweep compare --variant NAME "PATH=VALUE PATH=VALUE" [--variant ...]
                                                     # the same drops under several config variants, side by side
    .venv/bin/python -m bouncer sweep lagerr [--n 200]   # error in the mirror's assumed lag; high dead-time jitter
    .venv/bin/python -m bouncer sweep tilt [--n 200]     # how level the face must be after mounting
    .venv/bin/python -m bouncer sweep slip [--n 50]      # grip slip: the face tips a little further every bounce
    .venv/bin/python -m bouncer sweep sensitivity [--n 200]   # which randomized factor shows up in failures
    .venv/bin/python -m bouncer sweep levels [--n 200]   # the simulation's levels, from perfect ball data on an ideal
                                                     # arm to the lab's camera latency (bouncer/bounce/sim/levels.py)

Each study writes a new folder under results/ with its base config, per-run summaries and a summary table.
Runs go out over a process pool (14 processes by default; SIM_PROCS=n sets it).

The drop set (random_drop): release point within 3 cm of the face centre, height 15-45 cm (stratified, so a third
of the drops are below the 25 cm target apex), mount tilt within +/-1 deg per axis, the arm's dead-time share,
tangential restitution, drag, camera latency and noise, and the tracker-to-base calibration error (5 mm, 0.5 deg)
all drawn per drop. Seed 0 with n = 200 is the "standard 200 drops" every result in docs/control-and-simulation.md uses.
"""

import argparse
import json
import math
import os
import shlex
import time
from collections import Counter
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from bouncer.bounce.config import RunConfig, add_config_args, config_from_args
from bouncer.bounce.sim.levels import DESCRIPTIONS, LEVELS
from bouncer.config import apply_overrides
from bouncer.results import new_result_dir, write_json
from bouncer.scene import SPEED_PROBE

PROCS = int(os.environ.get("SIM_PROCS", 14))


def _one(cfg_dict):
    from bouncer.bounce.sim.world import run_episode
    summary, log = run_episode(RunConfig.from_dict(cfg_dict))
    summary["apex_h"] = [a["h"] for a in log["apexes"]]
    return summary


def run_many(cfgs, procs=PROCS):
    """Episode summaries, in order."""
    dicts = [c.to_dict() for c in cfgs]
    if procs <= 1 or len(dicts) == 1:
        return [_one(d) for d in dicts]
    with Pool(procs) as pool:
        return pool.map(_one, dicts, chunksize=1)


# ---- the randomized drop set ----------------------------------------------------------------------------------------

def random_drop(base, rng, height=None):
    """One hand drop with the unknowns randomized around base."""
    c = base.copy()
    r, a = 0.030 * math.sqrt(rng.random()), rng.uniform(0, 2 * math.pi)
    c.drop.dx, c.drop.dy = r * math.cos(a), r * math.sin(a)
    c.drop.height = rng.uniform(0.15, 0.45) if height is None else height
    rng.uniform(-math.pi, math.pi)      # was the rhythm strategy's release phase: still drawn, so the standard drop
                                        # set is the same 200 drops every earlier result used
    c.drop.tilt_bias_deg = rng.uniform(-1, 1, 2).tolist()
    c.arm.dead_share = rng.uniform(0.3, 0.8)
    c.physics.e_t = rng.uniform(0.6, 1.0)
    c.physics.cd = base.physics.cd * rng.uniform(0.8, 1.2)
    c.camera.latency = rng.uniform(0.010, 0.040)
    c.camera.noise = base.camera.noise * rng.uniform(0.7, 1.5)
    c.camera.calib_offset = rng.uniform(-0.005, 0.005, 3).tolist()
    axis = rng.normal(size=3)
    c.camera.calib_rotvec_deg = (axis / np.linalg.norm(axis) * rng.uniform(0, 0.5)).tolist()
    c.seed = int(rng.integers(2 ** 31))
    return c


def drop_set(base, n, seed):
    """n drops; release heights stratified over 15-45 cm (one per equal slice, shuffled)."""
    rng = np.random.default_rng(seed)
    heights = 0.15 + 0.30 * (np.arange(n) + rng.random(n)) / n
    rng.shuffle(heights)
    return [random_drop(base, rng, float(h)) for h in heights]


def tally(summaries, cfgs):
    """Pass rate, failure modes, guard activity and envelope peaks over runs."""
    n = len(summaries)
    passed = sum(s["pass"] for s in summaries)
    env = [s["envelope"] for s in summaries]
    apex = cfgs[0].control.mirror.h_target if cfgs else 0.25
    ratios = [s["impact_speed_ratio_median"] for s in summaries if s["impact_speed_ratio_median"] is not None]
    guard_keys = summaries[0]["guard_ticks"].keys() if summaries else []
    return {"n": n, "pass": passed, "pass_rate": passed / n if n else 0.0,
            "failures": dict(Counter(s["failure"] for s in summaries if not s["pass"]).most_common()),
            "survival_s_median": float(np.median([s["survival_s"] for s in summaries])),
            "bounces_median": float(np.median([s["bounces"] for s in summaries])),
            "low_energy_share": float(np.mean([c.drop.height < apex for c in cfgs])),
            "impact_speed_ratio_median": float(np.median(ratios)) if ratios else None,
            "runs_with_guard_action": {k: sum(s["guard_ticks"][k] > 0 for s in summaries) for k in guard_keys},
            "runs_with_arm_clamp": sum(s["arm_clamp_ticks"] > 0 for s in summaries),
            "peak_tcp_speed": max(e["peak_tcp_speed"] for e in env),
            "peak_tcp_acc": max(e["peak_tcp_acc"] for e in env),
            "envelope_violations": sum(e["violation"] for e in env),
            "min_margin": {k: min((e["min_margin"][k] for e in env if e["min_margin"][k] is not None), default=None)
                           for k in env[0]["min_margin"]},
            "speed_probe": {"limit_m_s": SPEED_PROBE, "runs_over": sum(e["peak_tcp_speed"] > SPEED_PROBE for e in env)}}


def run_rows(rows):
    """Run every row's drops in one pool. rows: {key: [RunConfig]}. -> {key: (tally, summaries)}."""
    keys = list(rows)
    res = run_many([c for k in keys for c in rows[k]])
    out, i = {}, 0
    for k in keys:
        part = res[i:i + len(rows[k])]
        out[k] = (tally(part, rows[k]), part)
        i += len(rows[k])
    return out


def _rows_varying(drops, variants):
    """{name: [drop with the variant's overrides]} for variants {name: ["path=value", ...]}."""
    return {name: [apply_overrides(d.copy(), sets) for d in drops] for name, sets in variants.items()}


def _finish(label, base, summary):
    out = new_result_dir(label)
    base.save(out / "base_config.json")
    write_json(out / "summary.json", summary)
    return out


# ---- studies --------------------------------------------------------------------------------------------------------

def study_dropset(base, n, seed, label):
    """The drop set at one setting. failed_runs.json keeps each failed run's config and summary."""
    cfgs = drop_set(base, n, seed)
    t0 = time.perf_counter()
    res = run_many(cfgs)
    tab = tally(res, cfgs)
    tab["wall_s"] = time.perf_counter() - t0
    out = _finish(label, base, tab)
    write_json(out / "runs.json", [{"drop": c.to_dict()["drop"], "seed": c.seed, "summary": s}
                                   for c, s in zip(cfgs, res)])
    write_json(out / "failed_runs.json", [{"index": i, "config": c.to_dict(), "summary": s}
                                          for i, (c, s) in enumerate(zip(cfgs, res)) if not s["pass"]])
    return out, tab


def _same(a, b):
    """Equal as written to JSON (so NaN equals NaN, and a tuple its list)."""
    return json.dumps(a, sort_keys=True) == json.dumps(b, sort_keys=True)


def compare_runs(runs, baseline):
    """[(index, [what differs])] between two runs.json lists, drop by drop. Exact: the same code on the same drop set
    gives the same numbers, so any difference is a change in behaviour. A drop only one list has is "missing"."""
    diffs = []
    for i in range(max(len(runs), len(baseline))):
        if i >= len(runs) or i >= len(baseline):
            diffs.append((i, ["missing"]))
            continue
        a, b = runs[i], baseline[i]
        if _same(a, b):
            continue
        keys = [k for k in sorted({*a, *b}) if k != "summary" and not _same(a.get(k), b.get(k))]
        sa, sb = a.get("summary", {}), b.get("summary", {})
        keys += [f"summary.{k}" for k in sorted({*sa, *sb}) if not _same(sa.get(k), sb.get(k))]
        diffs.append((i, keys))
    return diffs


def check_against_baseline(out, baseline):
    """Compare a dropset folder with a baseline folder: base config, then every drop. Prints the verdict.
    -> True if identical."""
    base_new = json.loads((out / "base_config.json").read_text())
    base_old = json.loads((baseline / "base_config.json").read_text())
    if not _same(base_new, base_old):
        print(f"baseline {baseline}: the base configs differ, so the drops are not comparable")
        return False
    diffs = compare_runs(json.loads((out / "runs.json").read_text()), json.loads((baseline / "runs.json").read_text()))
    if not diffs:
        print(f"baseline {baseline}: identical, drop by drop")
        return True
    print(f"baseline {baseline}: {len(diffs)} drops differ")
    for i, keys in diffs[:10]:
        print(f"  drop {i}: {', '.join(keys)}")
    return False


def study_compare(base, n, seed, label, variants):
    """The same drops under each variant. variants: {name: ["path=value", ...]} (an empty list is the base)."""
    t0 = time.perf_counter()
    done = run_rows(_rows_varying(drop_set(base, n, seed), variants))
    rows = [dict(variant=name, overrides=variants[name], **done[name][0]) for name in variants]
    summary = {"n": n, "seed": seed, "rows": rows, "wall_s": time.perf_counter() - t0}
    return _finish(label, base, summary), summary


LAG_ERRS = (-0.020, -0.010, -0.005, 0.0, 0.005, 0.010, 0.020)   # s, assumed lag minus the true lag
JITTER_HIGH = 0.010                                              # s, dead-time jitter (default 2 ms)


def study_lagerr(base, n, seed, label):
    """The mirror's assumed lag (tau_lag) off the arm's true lag by each LAG_ERRS value; and the arm's dead-time
    jitter at JITTER_HIGH. Each row differs from the nominal one in that factor only."""
    variants = {f"lag_err {1000 * e:+.0f} ms": [f"control.mirror.tau_lag={base.arm.lag + e}"] for e in LAG_ERRS}
    variants[f"jitter {1000 * JITTER_HIGH:.0f} ms"] = [f"arm.jitter={JITTER_HIGH}"]
    return study_compare(base, n, seed, label, variants)


TILT_LIMITS = (0.0, 0.25, 0.5, 1.0)          # deg per axis; the drop set draws the mount tilt within +/-1


def study_tilt(base, n, seed, label):
    """Each drop's drawn mount tilt scaled to each limit, nothing else changed."""
    drops = drop_set(base, n, seed)
    rows = {}
    for lim in TILT_LIMITS:
        row = []
        for d in drops:
            c = d.copy()
            c.drop.tilt_bias_deg = [lim * b for b in d.drop.tilt_bias_deg]
            row.append(c)
        rows[f"tilt {lim} deg"] = row
    t0 = time.perf_counter()
    done = run_rows(rows)
    summary = {"n": n, "seed": seed, "rows": [dict(variant=k, **v[0]) for k, v in done.items()],
               "wall_s": time.perf_counter() - t0}
    return _finish(label, base, summary), summary


SLIP_RATES = (0.0, 0.02, 0.05, 0.1, 0.2)     # face tip per impact, degrees, always the same way


def study_slip(base, n, seed, label, sd=0.02):
    """The same drops at several grip-slip rates (each with a random tip of sd degrees per impact)."""
    variants = {f"slip {r} deg/hit": [f"drop.slip_deg_per_hit={r}", f"drop.slip_sd_deg={sd if r else 0.0}"]
                for r in SLIP_RATES}
    return study_compare(base, n, seed, label, variants)


FACTORS = {
    "drop height (m)": lambda c: c.drop.height,
    "drop offset (m)": lambda c: math.hypot(c.drop.dx, c.drop.dy),
    "mount tilt (deg)": lambda c: math.hypot(*c.drop.tilt_bias_deg),
    "dead-time share": lambda c: c.arm.dead_share,
    "tangential restitution": lambda c: c.physics.e_t,
    "drag coefficient": lambda c: c.physics.cd,
    "camera latency (s)": lambda c: c.camera.latency,
    "camera noise (m)": lambda c: c.camera.noise,
    "calibration offset (m)": lambda c: float(np.linalg.norm(c.camera.calib_offset)),
    "calibration rotation (deg)": lambda c: float(np.linalg.norm(c.camera.calib_rotvec_deg)),
}


def study_sensitivity(base, n, seed, label):
    """Failure rate in the lowest and highest third of each randomized factor over one drop set."""
    drops = drop_set(base, n, seed)
    res = run_many(drops)
    fail = np.array([not s["pass"] for s in res])
    rows = []
    for name, f in FACTORS.items():
        x = np.array([f(c) for c in drops])
        lo, hi = np.quantile(x, [1 / 3, 2 / 3])
        f_lo, f_hi = float(fail[x <= lo].mean()), float(fail[x >= hi].mean())
        rows.append({"factor": name, "fail_rate_low_third": f_lo, "fail_rate_high_third": f_hi,
                     "difference": f_hi - f_lo, "range": [float(x.min()), float(x.max())]})
    rows.sort(key=lambda r: -abs(r["difference"]))
    summary = {"n": n, "seed": seed, "pass_rate": float(1 - fail.mean()),
               "failures": dict(Counter(s["failure"] for s in res if not s["pass"])), "factors": rows}
    return _finish(label, base, summary), summary


def study_levels(base, n, seed, label):
    """Every simulation level on the same drops (bouncer/bounce/sim/levels.py): each level's overrides go onto each
    drop after its draw."""
    variants = {f"{name} {DESCRIPTIONS[name]}": LEVELS[name] for name in LEVELS}
    return study_compare(base, n, seed, label, variants)


def print_rows(rows):
    width = max([28] + [len(r["variant"]) for r in rows])
    for r in rows:
        ratio = r['impact_speed_ratio_median']
        print(f"  {r['variant']:{width}s} pass {r['pass']:3d}/{r['n']}  ({100 * r['pass_rate']:5.1f}%)  "
              f"survival median {r['survival_s_median']:5.2f} s  speed ratio "
              f"{ratio if ratio is None else round(ratio, 2)}"
              f"  failures {r['failures']}")


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer sweep", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("study", choices=("dropset", "compare", "lagerr", "tilt", "slip", "sensitivity", "levels"))
    ap.add_argument("--n", type=int, default=200)
    ap.add_argument("--drop-seed", type=int, default=0, help="seed of the drop set (0: the standard set)")
    ap.add_argument("--variant", nargs=2, action="append", metavar=("NAME", "OVERRIDES"), default=[],
                    help='compare: a named variant, its overrides space-separated: "a.b=1 c.d=2" ("" = base)')
    ap.add_argument("--label")
    ap.add_argument("--baseline", type=Path, metavar="RESULT_DIR",
                    help="dropset: compare every drop's record with this result folder's runs.json (and the base "
                         "configs); exit status 1 on any difference")
    add_config_args(ap)
    a = ap.parse_args(argv)
    if a.baseline is not None and a.study != "dropset":
        ap.error("--baseline is for the dropset study")
    if a.baseline is not None and not (a.baseline / "runs.json").exists():
        ap.error(f"--baseline: no runs.json in {a.baseline}")
    base = config_from_args(a)
    n, seed = a.n, a.drop_seed
    if a.study == "dropset":
        out, tab = study_dropset(base, n, seed, a.label or f"dropset-n{n}")
        print(json.dumps({k: tab[k] for k in ("pass", "n", "pass_rate", "failures", "survival_s_median",
                                              "impact_speed_ratio_median", "runs_with_guard_action", "wall_s")},
                         indent=1))
        if a.baseline is not None:
            same = check_against_baseline(out, a.baseline)
            print(out)
            return 0 if same else 1
    elif a.study == "compare":
        if not a.variant:
            ap.error("compare needs at least one --variant NAME OVERRIDES")
        variants = {name: shlex.split(sets) for name, sets in a.variant}
        out, summary = study_compare(base, n, seed, a.label or f"compare-n{n}", variants)
        print_rows(summary["rows"])
    elif a.study in ("lagerr", "tilt", "slip", "levels"):
        study = {"lagerr": study_lagerr, "tilt": study_tilt, "slip": study_slip, "levels": study_levels}[a.study]
        out, summary = study(base, n, seed, a.label or f"{a.study}-n{n}")
        print_rows(summary["rows"])
    else:
        out, summary = study_sensitivity(base, n, seed, a.label or f"sensitivity-n{n}")
        print(f"pass rate {summary['pass_rate']:.2f}, failures {summary['failures']}")
        for r in summary["factors"]:
            print(f"  {r['factor']:28s} fail low third {r['fail_rate_low_third']:.2f}  high third "
                  f"{r['fail_rate_high_third']:.2f}  diff {r['difference']:+.2f}")
    print(out)


if __name__ == "__main__":
    main()
