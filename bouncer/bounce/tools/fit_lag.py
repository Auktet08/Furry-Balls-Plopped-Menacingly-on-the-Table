"""Fit the arm's command-path lag (dead time + servo filter) from a live run's cycle log.

    .venv/bin/python -m bouncer fit-lag results/<stamp>-live-lite6/cycles.npz [--from 2.0] [--to 30.0]

The cycle log (bouncer/bounce/control/cycle_log.py) holds, every tick, the joint target streamed (q_cmd) and the angles
the arm reported (q_actual). command_path.fit_from_log finds the dead time Td and the filter time constant tau whose
response to q_cmd best matches q_actual; the total lag L = Td + 2 tau is what the mirror's tau_lag should be.

What to log for a good fit: motion on several joints that is neither tiny (the encoders' resolution and the
report's timing jitter swamp it) nor at the joint limits (the clamps would act). The bring-up's slow sine on the
stroke axis (bouncer/tools/lite6_check.py) is made for this.

The logged q_actual is not fresh at its tick: on the Lite 6 it is the SDK report thread's latest, from a 100 Hz
report, so on average about half a report period (5 ms) old, plus the network. That age is pure delay in the log,
not in the arm, so it is taken off the fitted dead time: --report-age (default REAL_REPORT_AGE_S for a log from a
'-lite6' run folder, 0 for a simulated arm's log, whose q_actual is exact).

Prints the fit and the RunConfig overrides that put it into the sim:
    --set arm.lag=<L> --set arm.dead_share=<Td/L> --set control.mirror.tau_lag=<L>
"""

import argparse
import json
from pathlib import Path

import numpy as np

from bouncer.bounce.sim.command_path import fit_from_log

MIN_MOTION_RAD = 0.01           # the span of q_cmd (largest joint) below which the fit means nothing
REAL_REPORT_AGE_S = 0.005       # mean age of the Lite 6's reported angles at a tick: half its 100 Hz report period
                                # (the network's share, under a millisecond on a direct cable, is left in)


def load_cycles(path, t_from=None, t_to=None):
    """(t, q_cmd, q_actual) from a cycle log, rows without a reported angle dropped, cut to [t_from, t_to] s from
    the log's start."""
    d = np.load(path)
    t, q_cmd, q_act = d["t"], d["q_cmd"], d["q_actual"]
    rel = t - t[0]
    keep = ~np.isnan(q_act).any(axis=1) & ~np.isnan(q_cmd).any(axis=1)
    if t_from is not None:
        keep &= rel >= t_from
    if t_to is not None:
        keep &= rel <= t_to
    return t[keep], q_cmd[keep], q_act[keep]


def fit_cycle_log(path, t_from=None, t_to=None):
    """-> fit_from_log's dict, plus the motion span and the tick spacing it saw."""
    t, q_cmd, q_act = load_cycles(path, t_from, t_to)
    if len(t) < 100:
        raise ValueError(f"{path}: only {len(t)} usable rows (need q_actual on at least 100 ticks)")
    gaps = np.diff(t)
    if gaps.max() > 3 * np.median(gaps):
        print(f"warning: the log has gaps up to {1000 * gaps.max():.1f} ms (median tick "
              f"{1000 * np.median(gaps):.2f} ms); the fit assumes evenly spaced ticks")
    span = float(np.max(np.ptp(q_cmd, axis=0)))
    if span < MIN_MOTION_RAD:
        raise ValueError(f"{path}: the joint targets barely move ({np.degrees(span):.2f} deg); nothing to fit")
    fit = fit_from_log(t, q_cmd, q_act)
    fit["motion_span_deg"] = float(np.degrees(span))
    fit["tick_ms"] = float(1000 * np.median(gaps))
    fit["rows"] = int(len(t))
    return fit


def correct_for_report_age(fit, age):
    """The fit with the logged angles' age taken off its dead time and total lag (the raw values kept as *_logged).
    The dead time is not taken below 0."""
    out = dict(fit)
    out["dead_logged"], out["lag_logged"], out["report_age"] = fit["dead"], fit["lag"], age
    cut = min(age, fit["dead"])
    out["dead"], out["lag"] = fit["dead"] - cut, fit["lag"] - cut
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bouncer fit-lag", description=__doc__.split("\n\n")[0])
    ap.add_argument("cycles", type=Path, help="a cycles.npz written by `bouncer live` or `bouncer sim`")
    ap.add_argument("--from", dest="t_from", type=float, help="ignore rows before this many s into the log")
    ap.add_argument("--to", dest="t_to", type=float, help="ignore rows after this many s into the log")
    ap.add_argument("--report-age", type=float, help="mean age of the logged q_actual at its tick, s, taken off the "
                    f"dead time (default: {REAL_REPORT_AGE_S} for a '-lite6' run folder, else 0)")
    a = ap.parse_args(argv)
    fit = fit_cycle_log(a.cycles, a.t_from, a.t_to)
    age = a.report_age
    if age is None:
        age = REAL_REPORT_AGE_S if a.cycles.resolve().parent.name.endswith("-lite6") else 0.0
    if age:
        fit = correct_for_report_age(fit, age)
        print(f"(q_actual taken as {1000 * age:.1f} ms old: dead time and lag reduced by that; "
              f"--report-age to change)")
    print(json.dumps(fit, indent=2))
    share = fit["dead"] / fit["lag"] if fit["lag"] > 0 else 0.5
    print(f"\nlag {1000 * fit['lag']:.1f} ms = dead {1000 * fit['dead']:.1f} ms + 2 x tau {1000 * fit['tau']:.1f} ms, "
          f"residual {np.degrees(fit['residual_rad']):.3f} deg rms")
    print(f"--set arm.lag={fit['lag']:.4f} --set arm.dead_share={share:.3f} "
          f"--set control.mirror.tau_lag={fit['lag']:.4f}")
    out = a.cycles.with_name("lag_fit.json")
    out.write_text(json.dumps(fit, indent=2) + "\n")
    print(out)


if __name__ == "__main__":
    main()
