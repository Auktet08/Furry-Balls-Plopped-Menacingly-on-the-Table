"""The drop-set comparison against a baseline folder (`bouncer sweep dropset --baseline`): the check that a change
leaves every drop unchanged."""

import json

from bouncer.bounce.sim.sweep import check_against_baseline, compare_runs


def run(seed, passed=True, bounces=22, ratio=1.0):
    return {"drop": {"height": 0.25}, "seed": seed,
            "summary": {"pass": passed, "bounces": bounces, "impact_speed_ratio_median": ratio}}


def test_identical_runs_have_no_differences():
    runs = [run(1), run(2, ratio=float("nan"))]          # NaN equals NaN, as written to JSON
    assert compare_runs(runs, [run(1), run(2, ratio=float("nan"))]) == []


def test_each_differing_drop_names_what_differs():
    old = [run(1), run(2), run(3)]
    new = [run(1), run(2, passed=False, bounces=7), run(4)]
    assert compare_runs(new, old) == [(1, ["summary.bounces", "summary.pass"]), (2, ["seed"])]


def test_a_drop_only_one_side_has_is_missing():
    assert compare_runs([run(1)], [run(1), run(2)]) == [(1, ["missing"])]
    assert compare_runs([run(1), run(2)], [run(1)]) == [(1, ["missing"])]


def write_folder(path, runs, base=None):
    path.mkdir()
    (path / "runs.json").write_text(json.dumps(runs))
    (path / "base_config.json").write_text(json.dumps(base or {"seed": 0}))
    return path


def test_the_folder_check_compares_base_configs_first(tmp_path, capsys):
    old = write_folder(tmp_path / "old", [run(1)])
    assert check_against_baseline(write_folder(tmp_path / "same", [run(1)]), old)
    assert not check_against_baseline(write_folder(tmp_path / "other", [run(1)], base={"seed": 1}), old)
    assert "base configs differ" in capsys.readouterr().out
    assert not check_against_baseline(write_folder(tmp_path / "changed", [run(1, bounces=3)]), old)
    assert "drop 0: summary.bounces" in capsys.readouterr().out
