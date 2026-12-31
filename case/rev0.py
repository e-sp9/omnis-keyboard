"""Byte lock for the REV.0 release (keyboard fingerprint 3cfcdd737582)."""

import json
import os
from pathlib import Path

from omnis_case import manifest

HERE = Path(__file__).resolve().parent


def verify(root=HERE):
    if manifest.MODEL != "REV.0":
        return
    groups = json.loads((HERE / "rev0.json").read_text())
    expected = groups["core"] | groups["other"]
    actual = set()
    for folder in ("stl", "3mf", "foam"):
        directory = root / folder
        if directory.is_symlink() or not directory.is_dir():
            raise ValueError(f"REV.0: {directory}")
        for path in directory.iterdir():
            if path.is_symlink() or not path.is_file():
                raise ValueError(f"REV.0: {path}")
            actual.add(str(path.relative_to(root)))
    if actual != expected.keys():
        raise ValueError(f"REV.0 ファイルの過不足: {sorted(actual ^ expected.keys())}")

    # No wildcards. Even the core unlock requires an explicit list of basenames.
    names = {Path(path).name: path for path in expected}
    allow = set()
    for name in filter(None, os.getenv("OMNIS_ALLOW_REV0_CHANGE", "").split(",")):
        if name not in names:
            raise ValueError(f"REV.0 解禁対象が不明: {name}")
        allow.add(names[name])
    if os.getenv("OMNIS_UNLOCK_FROZEN_CORE") != "1" and allow & groups["core"].keys():
        raise ValueError(f"REV.0 コア凍結: {sorted(allow & groups['core'].keys())}")
    for path, digest in expected.items():
        if path not in allow and manifest.digest(root / path) != digest:
            raise ValueError(f"REV.0 の無断変更: {path}")
