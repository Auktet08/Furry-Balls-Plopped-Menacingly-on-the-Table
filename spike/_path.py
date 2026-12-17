"""Puts the repository root on sys.path, so the spike scripts (run as `python spike/<script>.py`) can import the
bouncer package without installing it. Scripts import this before any bouncer module."""

import sys
from pathlib import Path

ROOT = str(Path(__file__).resolve().parent.parent)
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
