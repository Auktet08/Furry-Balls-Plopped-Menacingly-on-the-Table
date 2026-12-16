"""Fit the arm's command-path lag (dead time + servo filter) from a live run's cycle log.

    .venv/bin/python -m sim.fit_lag sim/results/<stamp>-live-lite6/cycles.npz [--from 2.0] [--to 30.0]

The cycle log (sim/cycle_log.py) holds, every tick, the joint target streamed (q_cmd) and the angles the arm reported
(q_actual). command_path.fit_from_log finds the dead time Td and the filter time constant tau whose response to
q_cmd best matches q_actual; the total lag L = Td + 2 tau is what the mirror's tau_lag should be.

What to log for a good fit: motion on several joints that is neither tiny (the encoders' resolution and the
report's timing jitter swamp it) nor at the joint limits (the clamps would act). The bring-up's slow sine on the
stroke axis (sim/lite6_check.py) is made for this.

Prints the fit and the RunConfig overrides that put it into the sim:
    --set arm.lag=<L> --set arm.dead_share=<Td/L> --set control.mirror.tau_lag=<L>
"""

import argparse
import json
from pathlib import Path

import numpy as np

from sim.command_path import fit_from_log

MIN_MOTION_RAD = 0.01           # the span of q_cmd (largest joint) below which the fit means nothing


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


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("cycles", type=Path, help="a cycles.npz written by sim.live")
    ap.add_argument("--from", dest="t_from", type=float, help="ignore rows before this many s into the log")
    ap.add_argument("--to", dest="t_to", type=float, help="ignore rows after this many s into the log")
    a = ap.parse_args(argv)
    fit = fit_cycle_log(a.cycles, a.t_from, a.t_to)
    print(json.dumps(fit, indent=2))
    share = fit["dead"] / fit["lag"] if fit["lag"] > 0 else 0.5
    print(f"\nlag {1000 * fit['lag']:.1f} ms = dead {1000 * fit['dead']:.1f} ms + 2 x tau {1000 * fit['tau']:.1f} ms, "
          f"residual {np.degrees(fit['residual_rad']):.3f} deg rms")
    print(f"--set arm.lag={fit['lag']:.4f} --set arm.dead_share={share:.3f} --set control.mirror.tau_lag={fit['lag']:.4f}")
    out = a.cycles.with_name("lag_fit.json")
    out.write_text(json.dumps(fit, indent=2) + "\n")
    print(out)


if __name__ == "__main__":
    main()
