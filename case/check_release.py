"""Check the REV.0 production meshes against Git and independent STL and 3MF builds."""

import argparse
import hashlib
import re
import subprocess
from pathlib import Path

from omnis_case import manifest
from omnis_case.params import DEFAULT

BASE = "435b5dec8936153d2298dda8962306d51be32abc"
RELIEVED = {
    "left_base.stl": "f2f81978aef7b940ed048e8ec4479002cbeb42321e7fec7d90003c13bd1b1b6b",
    "right_base.stl": "782a8c97a49e4ecd33dd505927e0cc1fd9b26f4f0a0dfabad278eca1317339a8",
}
HERE = Path(__file__).resolve().parent


# Keep the denied identifiers themselves out of the public sources.
DENIED = {
    "4acc6e465136c7bd067025e9677e1b288ee0be20f01099319497ba4826d64094",
    "55082bf6d9998ed8d1ec7836e0acf74e3d299980cc992066bf29109b6198e88b",
    "8056f86717e1a7b820a4d2adedd4e3ae9a02485e9f8bcb4241eb19c16af8dd4c",
    "23f716ec4c923fadf76ad14890654386c6d1c0d71b47a79cb313873a86389ba6",
}


def public_sources():
    if any(path.is_dir() for path in HERE.glob("keycap_*")):
        raise ValueError("Unexpected prototype directory")
    for path in [HERE.parent / "README.md", HERE.parent / "docs/concept.md", *HERE.rglob("*.md"), *HERE.rglob("*.py")]:
        tokens = re.findall(r"[a-z][a-z0-9-]*[0-9][a-z0-9-]*", re.sub(r" +(?=\d)", "", path.read_text().lower()))
        if any(hashlib.sha256(t.encode()).hexdigest() in DENIED for t in set(tokens)):
            raise ValueError(f"Restricted identifier in {path}")


def contour_hashes(data):
    """Hash the three outer silhouettes and the complete flat mating face."""
    import io

    import numpy as np
    import shapely
    import trimesh

    mesh = trimesh.load(io.BytesIO(data), file_type="stl")
    triangles = mesh.triangles

    # Retriangulation may subdivide a straight edge. Drop only collinear points.
    def digest(shape):
        return hashlib.sha256(shape.simplify(0).normalize().wkb).hexdigest()

    bed = triangles[np.all(abs(triangles[:, :, 2]) < 1e-5, axis=1)]
    hashes = [digest(shapely.union_all(shapely.polygons(bed[:, :, :2])))]
    for axis in range(3):
        front = triangles[mesh.face_normals[:, axis] > 0]
        projected = shapely.union_all(shapely.polygons(np.delete(front, axis, axis=2)))
        hashes.append(digest(shapely.Polygon(projected.exterior)))
    return hashes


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

    for name in sorted(expected):
        original = subprocess.check_output(["git", "show", f"{BASE}:case/stl/{name}"], cwd=HERE.parent)
        digest = hashlib.sha256(original).hexdigest()
        if name in RELIEVED:
            if digest == RELIEVED[name]:
                raise ValueError(f"Missing pad relief: {name}")
            if contour_hashes(original) != contour_hashes((folder / name).read_bytes()):
                raise ValueError(f"Silhouette or mating face changed: {name}")
        if manifest.digest(folder / name) != RELIEVED.get(name, digest):
            raise ValueError(f"Unexpected release mesh: {name}")
    print(f"{len(expected - RELIEVED.keys())} STL identical to {BASE}, "
          f"both upper cases retain silhouettes and mating faces, build.json and STL reproducible, "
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
