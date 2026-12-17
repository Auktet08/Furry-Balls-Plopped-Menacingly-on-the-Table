"""Result folders and their JSON files, shared by the simulator, the live runs and the tools."""

import json
from datetime import datetime
from pathlib import Path

import numpy as np

from bouncer import paths

RESULTS = paths.RESULTS


def new_result_dir(label):
    """results/<YYYYMMDD-HHMMSS>-<label>/, never an existing folder (a -2, -3 ... suffix if taken, also when
    several runs start in the same second: mkdir itself claims the name)."""
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    RESULTS.mkdir(parents=True, exist_ok=True)
    k = 1
    while True:
        path = RESULTS / (f"{stamp}-{label}" if k == 1 else f"{stamp}-{label}-{k}")
        try:
            path.mkdir()
            return path
        except FileExistsError:
            k += 1


def write_json(path, obj):
    Path(path).write_text(json.dumps(obj, indent=1, default=_to_json))


def _to_json(x):
    if isinstance(x, np.generic):
        return x.item()
    if isinstance(x, np.ndarray):
        return x.tolist()
    raise TypeError(type(x))
