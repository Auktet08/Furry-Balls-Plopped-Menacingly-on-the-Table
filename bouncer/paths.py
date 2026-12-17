"""Where things are on disk. The package runs from a checkout of the repository (python -m bouncer ..., or an
editable install), and its data lives next to it: one place for those paths, so a module that moves inside the package
can't lose its way."""

from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent          # the repository
RESULTS = ROOT / "results"                              # result folders: sim studies and live runs
RUNS = ROOT / "runs"                                    # recorded takes (not in git)
CALIB = ROOT / "calib"                                  # stereo calibrations, tracker-to-base transforms (not in git)
CONFIG = ROOT / "config"                                # tuned, machine-specific settings
MENAGERIE = ROOT / "third_party" / "mujoco_menagerie"   # git submodule (the Lite 6 model)
BOUNDS = ROOT / "workspace_bounds" / "bounds.yaml"      # the cell's keep-out boxes
CELL_CAD = ROOT / "workspace_bounds" / "Finalized Design - Coordinated with Doug Ball (1).STEP"   # the cell CAD
CELL_MESHES = ROOT / "workspace_bounds" / "meshes" / "cell"   # the cell CAD tessellated (cell_meshes.py; not in git)
