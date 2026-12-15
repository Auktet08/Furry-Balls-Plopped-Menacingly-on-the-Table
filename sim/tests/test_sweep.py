import json

import numpy as np
import pytest

from sim import run as run_mod
from sim import sweep
from sim.tests.arms import tuned
from sim.config import CameraConfig, RunConfig


@pytest.fixture
def tmp_dirs(tmp_path, monkeypatch):
    monkeypatch.setattr(run_mod, "RESULTS", tmp_path / "results")
    monkeypatch.setattr(sweep, "PARAMS_DIR", tmp_path / "params")
    return tmp_path


def mini(base):
    return sweep.study_grid(base, n=5, search_n=0, label="mini", lags=(0.040,), ens=(0.85,), rcs=(None, 1.0))


def test_two_cell_mini_sweep_writes_results_and_repeats(tmp_dirs):
    base = tuned(duration=3.0)
    out1, s1 = mini(base)
    out2, s2 = mini(base)
    assert out1 != out2 and (out1 / "summary.json").exists()
    files = sorted((tmp_dirs / "params").glob("*.json"))
    assert [f.name for f in files] == ["lag040_en085_rc1.0.json", "lag040_en085_rcflat.json"]
    strip = lambda s: [{k: v for k, v in r.items()} for r in s["cells"]]
    assert strip(s1) == strip(s2)
    assert all(r["n"] == 5 for r in s1["cells"])


def test_the_rhythm_stores_its_sets_apart_and_its_candidates_keep_its_four_parameters(tmp_dirs):
    rows = [dict(cell="lag040_en085_rcflat", lag=0.040, e_n=0.85, rc=None, params={}, shared_set=True,
                 pass_rate=1.0, n=1, failures={})]
    sweep.store_params(rows, tuned(strategy="rhythm"), "test")
    sweep.store_params(rows, tuned(), "test")
    assert (tmp_dirs / "params/rhythm/lag040_en085_rcflat.json").exists()
    assert (tmp_dirs / "params/lag040_en085_rcflat.json").exists()
    assert list(sweep.params_of(tuned(strategy="rhythm"))) == ["a_impact", "commit_delay", "tilt_max_deg",
                                                                    "timing_band"]
    assert list(sweep.params_of(tuned())) == ["commit_delay", "tilt_max_deg"]


def test_lookup_picks_the_nearest_cell_of_the_built_curvature(tmp_dirs):
    rows = [dict(cell=sweep.cell_name(lag, en, rc), lag=lag, e_n=en, rc=rc, params={"a_impact": -4.9},
                 shared_set=True, pass_rate=1.0, n=1, failures={})
            for lag in (0.020, 0.040, 0.060) for en in (0.80, 0.85, 0.90) for rc in (None, 1.0)]
    sweep.store_params(rows, tuned(), "test")
    f = sweep.lookup(0.045, 0.83, None, tmp_dirs / "params")
    assert f["cell"] == {"lag": 0.040, "e_n": 0.85, "rc": None}
    f = sweep.lookup(0.058, 0.81, 1.0, tmp_dirs / "params")
    assert f["cell"] == {"lag": 0.060, "e_n": 0.80, "rc": 1.0}
    with pytest.raises(ValueError, match="outside the swept range"):
        sweep.lookup(0.150, 0.85, None, tmp_dirs / "params")
    with pytest.raises(ValueError, match="outside the swept range"):
        sweep.lookup(0.040, 0.95, None, tmp_dirs / "params")
    with pytest.raises(ValueError, match="curvature"):
        sweep.lookup(0.040, 0.85, 0.6, tmp_dirs / "params")


@pytest.mark.parametrize("n", [5, 20, 50])
def test_every_drop_set_has_a_low_energy_share_of_at_least_20_percent(n):
    for cell in [(0.01, 0.75, None), (0.04, 0.85, 1.0), (0.12, 0.92, 0.6)]:
        drops = sweep.drop_set(sweep.cell_config(tuned(), *cell), n, sweep.cell_seed(*cell))
        heights = np.array([d.drop.height for d in drops])
        assert np.mean(heights < 0.25) >= 0.2
        assert heights.min() >= 0.15 and heights.max() <= 0.45


def test_cell_seed_off_grid_curvature():
    from sim.sweep import GRID_RC, cell_seed
    assert cell_seed(0.04, 0.85, GRID_RC[1]) == 400000 + 850 + 1      # recorded grids keep their seeds
    assert cell_seed(0.04, 0.85, 1.5) != cell_seed(0.04, 0.85, 1.4)    # off-grid values no longer raise


def test_params_file_brings_its_stages_unless_given(tmp_path):
    import argparse
    f = tmp_path / "p.json"
    f.write_text(json.dumps({"controller": {"a_impact": -4.0}, "stages": [1, 5]}))
    ap = argparse.ArgumentParser()
    run_mod.add_config_args(ap)
    c = run_mod.config_from_args(ap.parse_args(["--params", str(f)]))
    assert c.controller.stages == [1, 5] and c.stroke.a_impact == -4.0
    c = run_mod.config_from_args(ap.parse_args(["--params", str(f), "--stages", "1", "2"]))
    assert c.controller.stages == [1, 2]


def test_a_params_file_brings_its_strategy_and_older_files_are_the_rhythms(tmp_path):
    import argparse
    ap = argparse.ArgumentParser()
    run_mod.add_config_args(ap)
    old, new = tmp_path / "old.json", tmp_path / "new.json"
    old.write_text(json.dumps({"controller": {}, "stages": [1, 2, 3, 4, 5]}))
    new.write_text(json.dumps({"controller": {}, "strategy": "mirror", "stages": [1, 2, 3, 4]}))
    assert run_mod.config_from_args(ap.parse_args(["--params", str(old)])).strategy == "rhythm"
    assert run_mod.config_from_args(ap.parse_args(["--params", str(new)])).strategy == "mirror"
    c = run_mod.config_from_args(ap.parse_args(["--params", str(new), "--strategy", "rhythm"]))
    assert c.strategy == "rhythm" and c.controller.stages == [1, 2, 3, 4]


@pytest.mark.parametrize("study", ["band", "release"])
def test_band_and_release_refuse_the_mirror_before_any_run(study, tmp_dirs, monkeypatch):
    monkeypatch.setattr(sweep, "run_many", lambda jobs: pytest.fail("a run started"))
    monkeypatch.setattr("sys.argv", ["sweep", study])
    with pytest.raises(SystemExit) as e:
        sweep.main()
    assert e.value.code == 2


def test_the_tolerance_study_gives_the_mirror_no_time_error_rows(tmp_dirs, monkeypatch):
    run = {"pass": True, "commit_frames_median": 17.0, "commit_lead_ms_median": 190.0}
    monkeypatch.setattr(sweep, "run_many", lambda jobs: [run] * len(jobs))
    _, s = sweep.study_tolerance(tuned(), 2, 0, "tol")
    assert {r["error"] for r in s["table"]} == {"none", "dx"} and not any(k.endswith(":dt") for k in s["tolerance"])
    _, s = sweep.study_tolerance(tuned(strategy="rhythm"), 2, 0, "tol")
    assert {r["error"] for r in s["table"]} == {"none", "dt", "dx"}


def test_studies_use_the_lowpeak_design_when_the_shape_is_lowpeak():
    from sim.world import stroke_design
    c = tuned()
    sine = stroke_design(c)
    c.stroke.shape = "lowpeak"
    low = stroke_design(c)
    assert low.shape == "lowpeak" and sine.shape != "lowpeak"
    assert low.freq == pytest.approx(sine.freq)


def test_dropset_writes_the_logs_of_its_failed_runs_only(tmp_dirs, monkeypatch):
    good = tuned(duration=3.0, strategy="rhythm")
    good.command.lag, good.command.jitter = 0.0, 0.0
    good.camera = CameraConfig(jitter=0.0, late_frac=0.0, alias_frac=0.0, noise=0.0, latency=0.0)
    beside = good.copy()
    beside.drop.dx = 0.075 + 0.10
    monkeypatch.setattr(sweep, "drop_set", lambda base, n, seed: [good.copy(), beside, good.copy()])
    out, tab, _, _ = sweep.study_dropset(good, 3, 0, "forced")
    failed = json.loads((out / "failed_runs.json").read_text())
    assert tab["pass"] == 2 and [f["index"] for f in failed] == [1]
    f = failed[0]
    assert f["summary"]["failure"] == "missed paddle"
    assert RunConfig.from_dict(f["config"]).drop.dx == pytest.approx(0.175)
    assert f["bounces"] == [] and f["apexes"] == [] and len(f["commits"]) >= 1 and "skips" in f


def differs_only_in(rows, fields):
    """Every row's configs equal the first row's, apart from the given (section, field) pairs."""
    strip = lambda c: {s: {k: v for k, v in sec.items() if (s, k) not in fields} if isinstance(sec, dict) else sec
                       for s, sec in c.to_dict().items()}
    first = [strip(c) for c in rows[0]]
    return all([strip(c) for c in r] == first for r in rows[1:])


def test_release_rows_differ_only_in_the_release_timing():
    rows = sweep.release_jobs(tuned(), 5, 0)
    timing = {("drop", "phase"), ("drop", "release_err")}
    plain = [cfgs for (variant, _), cfgs in rows.items() if variant == "own height"]
    cued = [cfgs for (variant, _), cfgs in rows.items() if variant == "cue for 25 cm"]
    assert len(plain) == 5 and len(cued) == 4                      # uniform phase + 4 sigmas; 4 sigmas
    assert differs_only_in(plain, timing) and differs_only_in(cued, timing)
    assert all(c.drop.phase is None and c.drop.release_err == 0 for c in rows[("own height", 0.0)])
    assert all(0.22 <= c.drop.height <= 0.28 and c.drop.cue_height == 0.25 for c in rows[("cue for 25 cm", 0.0)])
    errs = [[c.drop.release_err for c in rows[("own height", s)]] for s in (0.030, 0.060)]
    assert np.allclose(np.multiply(errs[0], 2), errs[1])           # one draw per drop, scaled by sigma


def test_tilt_rows_differ_only_in_the_tilt_bias_and_the_zero_row_has_none():
    rows = sweep.tilt_jobs(tuned(), 5, 0)
    assert sorted(rows) == [0.0, 0.25, 0.5, 1.0]
    assert differs_only_in(list(rows.values()), {("drop", "tilt_bias_deg")})
    assert all(c.drop.tilt_bias_deg == [0.0, 0.0] for c in rows[0.0])
    for lim, cfgs in rows.items():
        assert all(max(abs(b) for b in c.drop.tilt_bias_deg) <= lim for c in cfgs)
    full = [c.drop.tilt_bias_deg for c in rows[1.0]]
    assert np.allclose(np.multiply(full, 0.25), [c.drop.tilt_bias_deg for c in rows[0.25]])


def test_lagerr_rows_differ_from_the_0_ms_row_only_in_their_factor():
    rows = sweep.lagerr_jobs(tuned(), 5, 0)
    field = {"lag_err": ("mirror", "lag_err"), "jitter": ("command", "jitter"), "pos_err": ("controller", "pred_err_x")}
    ref = rows[("lag_err", 0.0)]
    assert len(rows) == len(sweep.LAG_ERRS) + 1 + len(sweep.POS_ERRS)
    for (factor, value), cfgs in rows.items():
        assert differs_only_in([ref, cfgs], {field[factor]})
        sec, name = field[factor]
        assert all(getattr(getattr(c, sec), name) == value for c in cfgs)
    assert all(c.mirror.lag_err == 0.0 and c.command.jitter == tuned().command.jitter for c in ref)


def test_a_lag_error_of_0_reproduces_the_nominal_mirror_drop_set():
    """The 0 ms row is the stage 1-4 nominal drop set: its first drops give the stored summaries (UR5e, recorded
    before the UR10e)."""
    from pathlib import Path
    from sim.run import _np
    folder = Path(sweep.__file__).parent / "results/20261214-035736-mirror-dropset-n200-stages1234-levelfirst"
    stored = json.loads((folder / "runs.json").read_text())
    base = RunConfig.load(folder / "base_config.json")        # a UR5e run: loads as the UR5e and still repeats
    assert base.physics.arm == "ur5e"
    drops = sweep.lagerr_jobs(base, 200, 0)[("lag_err", 0.0)][:4]
    for d, s, rec in zip(drops, sweep.run_many(drops), stored):
        s = json.loads(json.dumps(s, default=_np))
        s["envelope"].pop("tcp_over_speed_probe_share")         # reported since that run
        s["envelope"]["min_margin"].pop("limits_deg")             # reported since the Lite 6
        assert d.seed == rec["seed"] and s == rec["summary"]
