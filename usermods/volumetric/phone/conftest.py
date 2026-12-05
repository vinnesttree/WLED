"""Lets `pytest tests` run from this folder: puts phone/ (the `treelights` package) on sys.path."""

import sys
from pathlib import Path

_HERE = str(Path(__file__).resolve().parent)
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)
