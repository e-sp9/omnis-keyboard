"""Verify the A-5.10.0 default release against a second build and A-5.9.0."""

import argparse
import hashlib
import json
import subprocess
from pathlib import Path

from omnis_a import manifest
from omnis_a.params import DEFAULT

BASE = "ae7eaeb2ae206c0b04b26b9761b20bb1287a9e95"
CHANGED = {
    "left_base.stl", "left_corner_module.stl", "left_corner_pcb_mock.stl", "left_foot.stl",
    "left_main_pcb_mock.stl", "left_plate.stl", "rear_usb_pcb_mock.stl", "right_base.stl",
    "right_foot.stl", "right_main_pcb_mock.stl", "right_plate.stl", "roof_fit_test.stl", "web_fit_test.stl",
}
ADDED = {
    "left_control_frame.stl", "latch_fit_test.stl", "landing_fit_test.stl", "light_fit_test.stl", "crest_fit_test.stl",
}
NEW_PROJECTS = {"03b_black_control_frame.3mf", "07j_black_corner_fit.3mf"}
CHANGED_PLATES = {"01a", "01b", "02a", "02b", "02c", "02d", "03", "07f", "07g", "08a", "08b"}
HERE = Path(__file__).resolve().parent


def verify(folder, repeat):
    if repeat.resolve() == folder.resolve():
        raise ValueError("別の出力先でビルドし直してください")
    _, p, files = manifest.load_intact_set(folder, None, None)
    expected = set(files.values())
    if p != DEFAULT or len(expected) != 47 or not CHANGED <= expected:
        raise ValueError("既定値の47点が必要です")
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
    if old != expected - ADDED or len(old) != 42:
        raise ValueError("前版とファイル一覧が一致しません")
    differences = {
        name
        for name in old
        if hashlib.sha256(git("show", tree + "/" + name)).hexdigest() != manifest.digest(folder / name)
    }
    if differences != CHANGED:
        raise ValueError(f"予定との差分 {sorted(differences ^ CHANGED)}")
    same = json.loads((folder / manifest.NAME).read_text())["unchanged_sha256_from_A-5.9.0-35deg"]
    if same != {name: manifest.digest(folder / name) for name in old - differences}:
        raise ValueError("前版と共通のSHA-256が記録と一致しません")
    print(
        f"47 STL + build.json 一致、前版から変更{len(differences)}点、SHA-256一致{len(same)}点。"
        f"一式の指紋 {manifest.fingerprint(folder, files)}"
    )


def verify_projects(repeat):
    from build_3mf import PLATES, PROJECTS, check_project

    if repeat.resolve() == PROJECTS.resolve():
        raise ValueError("Supply an independent 3MF build")
    expected = {f"{name}.3mf" for name in PLATES}
    old = subprocess.check_output(["git", "ls-tree", "--name-only", "--full-tree", f"{BASE}:case/a/3mf"], cwd=HERE)
    if len(expected) != 26 or set(old.decode().splitlines()) != expected - NEW_PROJECTS:
        raise ValueError("Unexpected change in project list")
    for folder in (PROJECTS, repeat):
        if {file.name for file in folder.glob("*.3mf")} != expected:
            raise ValueError(f"Unexpected project list: {folder}")
    for name, items in PLATES.items():
        path = PROJECTS / f"{name}.3mf"
        check_project(path, items)
        if manifest.digest(path) != manifest.digest(repeat / path.name):
            raise ValueError(f"3MF build differs: {path.name}")
        if path.name not in NEW_PROJECTS:
            previous = subprocess.check_output(["git", "show", f"{BASE}:case/a/3mf/{path.name}"], cwd=HERE)
            if (manifest.digest(path) != hashlib.sha256(previous).hexdigest()) != (name.split("_")[0] in CHANGED_PLATES):
                raise ValueError(f"Unexpected change set since A-5.9.0: {path.name}")
    print(f"{len(expected)} unsliced projects: identical SHA-256, 13 identical to ae7eaeb2")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repeat", type=Path)
    parser.add_argument("--projects", type=Path, help="also compare with an independent 3MF build")
    args = parser.parse_args()
    verify(HERE / "stl", args.repeat)
    if args.projects:
        verify_projects(args.projects)
