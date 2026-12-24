"""Verify the A-5.13.0 default release against a second build and A-5.12.0."""

import argparse
import hashlib
import json
import re
import subprocess
from pathlib import Path

from omnis_a import manifest
from omnis_a.params import DEFAULT

BASE = "7a2cf53a15a1e6f131c383e9961e01539dd41f0a"
CHANGED = {"keycap_1u.stl", "keycap_voice.stl", "cap_fit_test.stl"}
ADDED = {"keycap_home.stl", "keycap_thumb_main.stl", "keycap_thumb_sub.stl", "keycap_click.stl"}
REMOVED = {"keycap_space.stl", "keycap_enter.stl"}
CHANGED_PLATES = {"05", "06a", "06b", "07e", "07f"}
ADDED_PLATES = set()
HERE = Path(__file__).resolve().parent


# Keep the denied identifiers themselves out of the public sources.
DENIED = {
    "4acc6e465136c7bd067025e9677e1b288ee0be20f01099319497ba4826d64094",
    "55082bf6d9998ed8d1ec7836e0acf74e3d299980cc992066bf29109b6198e88b",
    "8056f86717e1a7b820a4d2adedd4e3ae9a02485e9f8bcb4241eb19c16af8dd4c",
    "23f716ec4c923fadf76ad14890654386c6d1c0d71b47a79cb313873a86389ba6",
}


def public_sources():
    for path in [HERE.parents[1] / "README.md", *HERE.rglob("*.md"), *HERE.rglob("*.py")]:
        tokens = re.findall(r"[a-z][a-z0-9-]*[0-9][a-z0-9-]*", re.sub(r" +(?=\d)", "", path.read_text().lower()))
        if any(hashlib.sha256(t.encode()).hexdigest() in DENIED for t in set(tokens)):
            raise ValueError(f"Restricted identifier in {path}")
    if (HERE / "keycap_opus17").exists():
        raise ValueError("Unexpected prototype directory")


def verify(folder, repeat):
    public_sources()
    if repeat.resolve() == folder.resolve():
        raise ValueError("別の出力先でビルドし直してください")
    _, p, files = manifest.load_intact_set(folder, None, None)
    expected = set(files.values())
    if p != DEFAULT or len(expected) != 51 or not CHANGED | ADDED <= expected:
        raise ValueError("既定値の51点が必要です")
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
    if old != (expected - ADDED) | REMOVED:
        raise ValueError("前版とファイル一覧が一致しません")
    differences = {
        name
        for name in old & expected
        if hashlib.sha256(git("show", tree + "/" + name)).hexdigest() != manifest.digest(folder / name)
    }
    if differences != CHANGED:
        raise ValueError(f"予定との差分 {sorted(differences ^ CHANGED)}")
    same = json.loads((folder / manifest.NAME).read_text())["unchanged_sha256_from_A-5.12.0-35deg"]
    if same != {name: manifest.digest(folder / name) for name in old - differences - REMOVED}:
        raise ValueError("前版と共通のSHA-256が記録と一致しません")
    print(
        f"{len(expected)} STL + build.json 一致、前版から変更{len(differences)}点、追加{len(ADDED)}点、SHA-256一致{len(same)}点。"
        f"一式の指紋 {manifest.fingerprint(folder, files)}"
    )


def verify_projects(repeat):
    from build_3mf import PLATES, PROJECTS, check_project

    if repeat.resolve() == PROJECTS.resolve():
        raise ValueError("Supply an independent 3MF build")
    expected = {f"{name}.3mf" for name in PLATES}
    old = subprocess.check_output(["git", "ls-tree", "--name-only", "--full-tree", f"{BASE}:case/a/3mf"], cwd=HERE)
    if len(expected) != 27 or set(old.decode().splitlines()) != expected - ADDED_PLATES:
        raise ValueError("Unexpected change in project list")
    for folder in (PROJECTS, repeat):
        if {file.name for file in folder.glob("*.3mf")} != expected:
            raise ValueError(f"Unexpected project list: {folder}")
    for name, items in PLATES.items():
        path = PROJECTS / f"{name}.3mf"
        check_project(path, items)
        if manifest.digest(path) != manifest.digest(repeat / path.name):
            raise ValueError(f"3MF build differs: {path.name}")
        if path.name in ADDED_PLATES:
            continue
        previous = subprocess.check_output(["git", "show", f"{BASE}:case/a/3mf/{path.name}"], cwd=HERE)
        if (manifest.digest(path) != hashlib.sha256(previous).hexdigest()) != (name.split("_")[0] in CHANGED_PLATES):
            raise ValueError(f"Unexpected change set since A-5.12.0: {path.name}")
    print(f"{len(expected)} unsliced projects: identical SHA-256, "
          f"{len(expected) - len(CHANGED_PLATES) - len(ADDED_PLATES)} identical to {BASE[:8]}, {len(ADDED_PLATES)} added")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repeat", type=Path)
    parser.add_argument("--projects", type=Path, help="also compare with an independent 3MF build")
    args = parser.parse_args()
    verify(HERE / "stl", args.repeat)
    if args.projects:
        verify_projects(args.projects)
