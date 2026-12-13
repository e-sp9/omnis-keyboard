"""Verify the A-5.7.1 default release against a second build and A-5.7.0."""

import argparse
import hashlib
import subprocess
from pathlib import Path

from omnis_a import manifest
from omnis_a.params import DEFAULT

BASE = "0911a08c487edee5b0ac44c318c1ecd1e6d4979f"
CHANGED = {f"{name}.stl" for name in (*manifest.BASES, "rear_usb_pcb_mock")}
NEW = {"rear_fit_test.stl", "rear_switch_slider.stl"}
HERE = Path(__file__).resolve().parent


def verify(folder, repeat):
    if repeat.resolve() == folder.resolve():
        raise ValueError("別の出力先でビルドし直してください")
    _, p, files = manifest.load_intact_set(folder, None, None)
    expected = set(files.values())
    if p != DEFAULT or len(expected) != 30 or not NEW <= expected:
        raise ValueError("既定値の30点が必要です")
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
        raise ValueError("前版との差分が2点の追加と一致しません")
    differences = {
        name
        for name in old
        if hashlib.sha256(git("show", tree + "/" + name)).hexdigest() != manifest.digest(folder / name)
    }
    if differences != CHANGED:
        raise ValueError(f"予定との差分 {sorted(differences ^ CHANGED)}")
    print(
        f"30 STL + build.json 一致、前版から変更5点、SHA-256一致23点、追加2点。"
        f"一式の指紋 {manifest.fingerprint(folder, files)}"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repeat", type=Path)
    verify(HERE / "stl", parser.parse_args().repeat)
