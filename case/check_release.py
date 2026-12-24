"""Check the REV.0 production meshes against Git and independent STL and 3MF builds."""

import argparse
import hashlib
import re
import subprocess
from pathlib import Path

from omnis_case import manifest
from omnis_case.params import DEFAULT

BASE = "dc86a24942b5b147cd9aba324777ad0d59cc6666"
HERE = Path(__file__).resolve().parent


# Keep the denied identifiers themselves out of the public sources.
DENIED = {
    "4acc6e465136c7bd067025e9677e1b288ee0be20f01099319497ba4826d64094",
    "55082bf6d9998ed8d1ec7836e0acf74e3d299980cc992066bf29109b6198e88b",
    "8056f86717e1a7b820a4d2adedd4e3ae9a02485e9f8bcb4241eb19c16af8dd4c",
    "23f716ec4c923fadf76ad14890654386c6d1c0d71b47a79cb313873a86389ba6",
}


def public_sources():
    if (HERE / "keycap_opus17").exists():
        raise ValueError("Unexpected prototype directory")
    for path in [HERE.parent / "README.md", HERE.parent / "docs/concept.md", *HERE.rglob("*.md"), *HERE.rglob("*.py")]:
        tokens = re.findall(r"[a-z][a-z0-9-]*[0-9][a-z0-9-]*", re.sub(r" +(?=\d)", "", path.read_text().lower()))
        if any(hashlib.sha256(t.encode()).hexdigest() in DENIED for t in set(tokens)):
            raise ValueError(f"Restricted identifier in {path}")


def verify(folder, repeat):
    public_sources()
    if repeat.resolve() == folder.resolve():
        raise ValueError("別の出力先でビルドし直してください")
    _, p, files = manifest.load_intact_set(folder, None, None)
    expected = set(files.values())
    if p != DEFAULT or len(expected) != 28:
        raise ValueError("既定値の28点が必要です")
    for path in (folder, repeat):
        if {file.name for file in path.iterdir()} != expected | {manifest.NAME}:
            raise ValueError(f"{path} のファイル一覧が一致しません")
        if set(manifest.registered(path)) != expected:
            raise ValueError(f"{path} の登録が本番部品と一致しません")
    for name in sorted(expected | {manifest.NAME}):
        if manifest.digest(folder / name) != manifest.digest(repeat / name):
            raise ValueError(f"再生成した {name} が一致しません")

    # Locate the reference meshes independently of the historical directory layout.
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=HERE.parent)

    paths = git("ls-tree", "-r", "--name-only", BASE, "--", "case").decode().splitlines()
    for name in sorted(expected):
        source, = [path for path in paths if Path(path).name == name]
        original = git("show", f"{BASE}:{source}")
        # Binary STL stores each triangle's ordered vertices directly in its record.
        # Byte equality also checks the face order, normals, header and attribute bytes.
        if original != (folder / name).read_bytes():
            raise ValueError(f"STL differs from {BASE}: {name}")
    print(f"{len(expected)} STL identical to {BASE}, build.json and STL reproducible, "
          f"fingerprint {manifest.fingerprint(folder, files)}")


def verify_projects(repeat):
    from build_3mf import PLATES, PROJECTS, check_project

    if repeat.resolve() == PROJECTS.resolve():
        raise ValueError("Supply an independent 3MF build")
    expected = {f"{name}.3mf" for name in PLATES}
    if len(expected) != 12 or {part for items in PLATES.values() for part, _, _ in items} != set(manifest.PARTS):
        raise ValueError("Unexpected production set")
    for folder in (PROJECTS, repeat):
        if {file.name for file in folder.iterdir()} != expected:
            raise ValueError(f"Unexpected project list: {folder}")
    for name, items in PLATES.items():
        path = PROJECTS / f"{name}.3mf"
        check_project(path, items)
        if manifest.digest(path) != manifest.digest(repeat / path.name):
            raise ValueError(f"3MF build differs: {path.name}")
    print(f"{len(expected)} unsliced projects: identical SHA-256")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repeat", type=Path)
    parser.add_argument("--projects", type=Path, help="also compare with an independent 3MF build")
    args = parser.parse_args()
    verify(HERE / "stl", args.repeat)
    if args.projects:
        verify_projects(args.projects)
