"""Byte lock for the REV.0 release (keyboard fingerprint 2a516f177bb4)."""

import argparse
import json
import os
import subprocess
from pathlib import Path

from omnis_case import manifest

HERE = Path(__file__).resolve().parent


def verify(root=HERE):
    if manifest.MODEL != "REV.0":
        return
    groups = json.loads((HERE / "rev0.json").read_text())
    expected = groups["core"] | groups["other"]
    # A test piece must stay out of the release even if added to the byte lock.
    published = {f"stl/{part}.stl" for part in manifest.PARTS} | {"stl/keycap_tray.stl", f"stl/{manifest.NAME}"}
    locked = {name for name in expected if name.startswith("stl/")}
    if locked != published:
        raise ValueError(f"REV.0 配布対象の過不足: {sorted(locked ^ published)}")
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


def check_base(base, target="origin/main", *, repo=HERE.parent):
    """Require a fast-forward with no net changes to fabrication or its checks."""
    def git(*args):
        result = subprocess.run(["git", *args], cwd=repo, capture_output=True)
        if result.returncode:
            raise ValueError(f"git {args[0]}: {result.stderr.decode(errors='replace').strip()}")
        return result.stdout

    def commit(ref):
        return git("rev-parse", "--verify", "--end-of-options", f"{ref}^{{commit}}").decode().strip()

    start, end = commit(base), commit(target)
    try:
        git("merge-base", "--is-ancestor", start, end)
    except ValueError as error:
        raise ValueError(f"基準からの前進を確認できません {base} → {target} ({error})") from error
    # A move out of case/ must expose the deleted path too. Never split on
    # whitespace or rely on Git's quoting of filenames.
    paths = git("diff", "--name-only", "-z", "--no-renames", "--ignore-submodules=none", start, end, "--")
    changed = []
    for path in filter(None, paths.split(b"\0")):
        if path in (b"README.md", b"case/README.md") or path.startswith(
                (b"case/preview/", b"docs/", b"firmware/", b".github/")):
            continue
        if path.startswith(b"LICENSE") and b"/" not in path:
            continue
        changed.append(os.fsdecode(path))
    if changed:
        raise ValueError(f"造形の再検証が必要です {changed!r}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-base", help="検証開始時のコミットから造形に関わる変更がないか確認する")
    parser.add_argument("--target", help="比較先のコミット（既定は origin/main）")
    args = parser.parse_args()
    if args.target is not None and args.check_base is None:
        parser.error("--target には --check-base が必要です")
    try:
        verify()
        if args.check_base is not None:
            check_base(args.check_base, args.target if args.target is not None else "origin/main")
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    print("検査に合格しました。")


if __name__ == "__main__":
    main()
