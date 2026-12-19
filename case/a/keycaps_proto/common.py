"""Shared paths and settings for the keycap prototypes.

The prototype reads the case A code in ``case/a/omnis_a`` but never writes there.
Disposable output (slices, G-code, caches) goes to ``$OMNIS_SCRATCH``.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
CASE_A = HERE.parent
if str(CASE_A) not in sys.path:
    sys.path.insert(0, str(CASE_A))
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from omnis_a.params import DEFAULT, MODEL  # noqa: E402

P = DEFAULT
STL_DIR = HERE / "stl"
MF_DIR = HERE / "3mf"
RENDER_DIR = HERE / "renders"
RESULT_DIR = HERE / "results"
CASE_STL = CASE_A / "stl"


def scratch(*parts: str) -> Path:
    root = Path(os.environ.get("OMNIS_SCRATCH", "/tmp/omnis-scratch-keycaps-proto")).resolve()
    if str(root).startswith(str(CASE_A.parent.parent)):
        raise RuntimeError("OMNIS_SCRATCH must be outside the repository")
    out = root.joinpath(*parts)
    out.mkdir(parents=True, exist_ok=True)
    return out
