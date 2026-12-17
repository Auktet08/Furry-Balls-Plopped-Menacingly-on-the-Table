"""fit_lag on a synthetic cycle log: the command-path model's own response is fitted back to its lag."""

import json

import numpy as np
import pytest

from bouncer.bounce.config import ArmResponseConfig
from bouncer.bounce.control.cycle_log import CycleLogger
from bouncer.bounce.sim.command_path import CommandPath
from bouncer.bounce.tools.fit_lag import fit_cycle_log, main

DT = 0.004


def synthetic_log(path, lag=0.050, share=0.5, seconds=8.0, amp=0.15):
    cfg = ArmResponseConfig(lag=lag, dead_share=share, jitter=0.0)
    q0 = np.array([1.5, 0.4, 2.2, 0.0, 1.0, 0.0])
    path_model = CommandPath(cfg, DT, q0)
    log = CycleLogger(path)
    for k in range(int(seconds / DT)):
        t = k * DT
        q_cmd = q0 + amp * np.sin(2 * np.pi * np.array([0.7, 1.1, 0.9, 0.5, 1.3, 0.6]) * t)
        q_act, _ = path_model.step(q_cmd)
        log.record(100.0 + t, np.zeros(6), q_cmd, q_act, 0, 0, -1, 0.1, 0)
    log.flush()
    return path


def test_fit_recovers_the_lag(tmp_path):
    fit = fit_cycle_log(synthetic_log(tmp_path / "cycles.npz", lag=0.050))
    assert fit["lag"] == pytest.approx(0.050, abs=0.002)
    assert fit["residual_rad"] < 1e-3
    assert fit["tick_ms"] == pytest.approx(4.0)


def test_still_arm_is_refused(tmp_path):
    with pytest.raises(ValueError, match="barely move"):
        fit_cycle_log(synthetic_log(tmp_path / "cycles.npz", amp=0.0))


def test_cli_writes_the_fit_next_to_the_log(tmp_path, capsys):
    main([str(synthetic_log(tmp_path / "cycles.npz", lag=0.064))])
    assert (tmp_path / "lag_fit.json").exists()
    assert "--set arm.lag=0.06" in capsys.readouterr().out


def test_a_real_arm_log_has_the_report_age_taken_off(tmp_path, capsys):
    """A log from a '-lite6' run folder: its q_actual is ~5 ms old at each tick, which is not arm lag."""
    run = tmp_path / "20261217-090000-live-lite6"
    run.mkdir()
    main([str(synthetic_log(run / "cycles.npz", lag=0.050))])
    out = capsys.readouterr().out
    assert "--set arm.lag=0.045" in out
    fit = json.loads((run / "lag_fit.json").read_text())
    assert fit["lag_logged"] == pytest.approx(0.050, abs=0.002) and fit["report_age"] == 0.005
    main([str(run / "cycles.npz"), "--report-age", "0"])                # the user's override wins
    assert "--set arm.lag=0.05" in capsys.readouterr().out
