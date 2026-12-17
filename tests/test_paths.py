"""bouncer/paths.py: where the package finds its data, with and without BOUNCER_DATA and BOUNCER_MENAGERIE (the
overrides that let every worktree share one copy of what git doesn't hold). The paths are worked out once, at
import, so each case runs in a fresh interpreter."""

import json
import os
import subprocess
import sys
from pathlib import Path

from bouncer import paths

NAMES = ("ROOT", "DATA", "RESULTS", "RUNS", "CALIB", "CONFIG", "MENAGERIE", "BOUNDS", "CELL_MESHES")


def paths_with(**env):
    """The paths a fresh `from bouncer import paths` works out under these environment variables (the two overrides
    unset unless given)."""
    clean = {k: v for k, v in os.environ.items() if k not in ("BOUNCER_DATA", "BOUNCER_MENAGERIE")}
    code = ("import json; from bouncer import paths; "
            f"print(json.dumps({{k: None if getattr(paths, k) is None else str(getattr(paths, k)) for k in {NAMES}}}))")
    out = subprocess.run([sys.executable, "-c", code], env={**clean, **env}, cwd=paths.ROOT,
                         capture_output=True, text=True, check=True)
    return {k: None if v is None else Path(v) for k, v in json.loads(out.stdout).items()}


def test_unset_everything_is_in_the_checkout():
    p = paths_with()
    root = p["ROOT"]
    assert root == paths.ROOT and p["DATA"] is None
    assert p["RUNS"] == root / "runs" and p["CALIB"] == root / "calib"
    assert p["CELL_MESHES"] == root / "workspace_bounds" / "meshes" / "cell"
    assert p["MENAGERIE"] == root / "third_party" / "mujoco_menagerie"


def test_an_empty_variable_counts_as_unset():
    assert paths_with(BOUNCER_DATA="", BOUNCER_MENAGERIE="  ") == paths_with()


def test_bouncer_data_moves_only_what_git_does_not_hold(tmp_path):
    p = paths_with(BOUNCER_DATA=str(tmp_path))
    data = tmp_path.resolve()
    assert p["DATA"] == data
    assert p["RUNS"] == data / "runs" and p["CALIB"] == data / "calib"
    assert p["CELL_MESHES"] == data / "workspace_bounds" / "meshes" / "cell"
    root = p["ROOT"]                                          # in git: stays with the checkout (a branch's own)
    assert p["RESULTS"] == root / "results" and p["CONFIG"] == root / "config"
    assert p["BOUNDS"] == root / "workspace_bounds" / "bounds.yaml"
    assert p["MENAGERIE"] == root / "third_party" / "mujoco_menagerie"


def test_bouncer_menagerie_points_at_another_checkout(tmp_path):
    p = paths_with(BOUNCER_MENAGERIE=str(tmp_path / "menagerie"))
    assert p["MENAGERIE"] == (tmp_path / "menagerie").resolve()
    assert p["DATA"] is None and p["CALIB"] == p["ROOT"] / "calib"


def test_a_relative_or_home_path_becomes_absolute(tmp_path):
    p = paths_with(BOUNCER_DATA="~/bouncer-data", HOME=str(tmp_path))
    assert p["DATA"] == (tmp_path / "bouncer-data").resolve()
    p = paths_with(BOUNCER_DATA="some-data")                  # relative: to the working directory (here the root)
    assert p["DATA"] == (paths.ROOT / "some-data").resolve() and p["DATA"].is_absolute()


def test_the_main_checkout_can_be_the_shared_data_folder():
    """BOUNCER_DATA is laid out like a checkout, so pointing it at a checkout changes nothing for that checkout."""
    assert paths_with(BOUNCER_DATA=str(paths.ROOT)) == {**paths_with(), "DATA": paths.ROOT}
