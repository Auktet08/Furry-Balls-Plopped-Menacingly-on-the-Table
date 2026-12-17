"""Where things are on disk. The package runs from a checkout of the repository (python -m bouncer ..., or an
editable install), and its data lives next to it: one place for those paths, so a module that moves inside the package
can't lose its way.

Two environment variables move what git doesn't hold out of the checkout, so that every worktree of the repository
shares one copy (docs/adr/0002-parallel-lanes.md):

    BOUNCER_DATA=<folder>        calib/, runs/ and workspace_bounds/meshes/cell/ live under it, instead of in the
                                 checkout. It is laid out like a checkout, so it can be the main checkout itself:
                                 then every worktree reads the main checkout's calibrations, takes and meshes.
    BOUNCER_MENAGERIE=<folder>   the MuJoCo Menagerie checkout to read the arm models from, instead of the submodule

Unset or empty, everything is where it always was. What git holds (results/, config/, the cell CAD and bounds.yaml)
stays in the checkout either way: a branch commits its own result folders. A Windows interpreter started from WSL
sees these variables only when WSLENV lists them, with /p to translate the path:
WSLENV=BOUNCER_DATA/p:BOUNCER_MENAGERIE/p.
"""

import os
from pathlib import Path


def _folder_from_env(name):
    """The absolute folder the environment variable names (~ expanded), or None when it is unset or empty."""
    value = os.environ.get(name, "").strip()
    return Path(value).expanduser().resolve() if value else None


ROOT = Path(__file__).resolve().parent.parent          # the repository
DATA = _folder_from_env("BOUNCER_DATA")                 # shared local data (None: the checkout holds it)
_LOCAL = DATA or ROOT

RESULTS = ROOT / "results"                              # result folders: sim studies and live runs (in git)
RUNS = _LOCAL / "runs"                                  # recorded takes (not in git)
CALIB = _LOCAL / "calib"                                # stereo calibrations, tracker-to-base transforms (not in git)
CONFIG = ROOT / "config"                                # tuned, machine-specific settings (in git)
MENAGERIE = (_folder_from_env("BOUNCER_MENAGERIE")      # the Lite 6 and gripper models: a git submodule
             or ROOT / "third_party" / "mujoco_menagerie")
BOUNDS = ROOT / "workspace_bounds" / "bounds.yaml"      # the cell's keep-out boxes
CELL_CAD = ROOT / "workspace_bounds" / "Finalized Design - Coordinated with Doug Ball (1).STEP"   # the cell CAD
CELL_MESHES = _LOCAL / "workspace_bounds" / "meshes" / "cell"   # the cell CAD tessellated (cell_meshes.py; not in git)
