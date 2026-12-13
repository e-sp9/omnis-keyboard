"""Verify the A-5.7.2 default release against a second build and A-5.7.1."""

import argparse
import hashlib
import json
import subprocess
from pathlib import Path

from omnis_a import manifest
from omnis_a.params import DEFAULT

BASE = "fb35e7713232fc06407aa41201d8a3b93079385b"
CHANGED = {
    "left_corner_module.stl",
    "left_corner_pcb_mock.stl",
    "left_encoder_mock.stl",
    "left_encoder_retainer.stl",
    "left_foot.stl",
    "left_main_pcb_mock.stl",
    "left_wheel.stl",
    "right_aa_mock.stl",
    "right_ball_pcb_mock.stl",
    "right_foot.stl",
    "right_main_pcb_mock.stl",
    "right_sensor_mock.stl",
}
NEW = {"dial_fit_test.stl"}
HERE = Path(__file__).resolve().parent


def verify(folder, repeat):
    if repeat.resolve() == folder.resolve():
        raise ValueError("別の出力先でビルドし直してください")
    _, p, files = manifest.load_intact_set(folder, None, None)
    expected = set(files.values())
    if p != DEFAULT or len(expected) != 31 or not NEW <= expected:
        raise ValueError("既定値の31点が必要です")
    for path in (folder, repeat):
        if {file.name for file in path.glob("*.stl")} != expected:
            raise ValueError(f"{path} のSTL一覧が一致しません")
    for name in sorted(expected | {manifest.NAME}):
        if manifest.digest(folder / name) != manifest.digest(repeat / name):
            raise ValueError(f"再生成した {name} が一致しません")

    def git(*args):
        return subprocess.check_output(["git", *args], cwd=HERE)

    tree = f"{BASE}:case/a/stl"
    old = {
        name
        for name in git("ls-tree", "--full-tree", "--name-only", tree).decode().splitlines()
        if name.endswith(".stl")
    }
    if old != expected - NEW:
        raise ValueError("前版とファイル一覧が一致しません")
    differences = {
        name
        for name in old
        if hashlib.sha256(git("show", tree + "/" + name)).hexdigest() != manifest.digest(folder / name)
    }
    if differences != CHANGED:
        raise ValueError(f"予定との差分 {sorted(differences ^ CHANGED)}")
    same = json.loads((folder / manifest.NAME).read_text())["unchanged_sha256_from_A-5.7.1-35deg"]
    if same != {name: manifest.digest(folder / name) for name in old - differences}:
        raise ValueError("前版と共通のSHA-256が記録と一致しません")
    print(
        f"31 STL + build.json 一致、前版から変更{len(differences)}点、追加{len(NEW)}点、SHA-256一致{len(same)}点。"
        f"一式の指紋 {manifest.fingerprint(folder, files)}"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repeat", type=Path)
    verify(HERE / "stl", parser.parse_args().repeat)
