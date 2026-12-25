"""Check the REV.0 production meshes against Git and independent STL and 3MF builds."""

import argparse
import hashlib
import io
import json
import re
import subprocess
import zipfile
from pathlib import Path

from omnis_case import manifest
from omnis_case.params import DEFAULT

PROJECT_BASE = "4a501a414bd794181d41a711c1bb5b4a9b09480d"
BEFORE_DRUM = "f98d81ae8f34bdce24118e57fc37a53fcb7b0924"
BASE = "5683e62a17cd3dcb7e0ff4f87106f83f002fa33b"
PILOTS = {
    "left_base.stl": "610496d9e0ac7d74e7aee721e2cbcf7609090a3eb9261beda0916b8be71dae1a",
    "left_battery_roof.stl": "4475427c738d5222288cd43d21c0a46adcb299822b07dd042232f78b7dc4a2dc",
    "left_control_frame.stl": "deb17fcab4a304a4a22baec2d321648563d3fe64699bac370fdc8f22f25c2626",
    "left_corner_module.stl": "5433aa23506118bc550077e966a69f4e5b46ac8d8c6e216444d455f5f564e8b0",
    "left_encoder_retainer.stl": "f4c305e05560ac1e30bcbc6bc130dfed3dce0ff5c5a79c6ad55a43c5b0f339d2",
    "left_foot.stl": "c85929cd496fbb12d153abd73bb4a3a9de8afd6888f741f2971f8908bd2b2b71",
    "left_plate.stl": "32d1620b8470c5915a70311c4375b0583a13d9e3c513f8706f91a524c99e75fa",
    "left_wheel.stl": "e755e65d2eb643706f83a247df2fb045eec11eb81bc9820714c4582ca94def38",
    "right_base.stl": "c3643ca9d5916cb66c39e1e1672ae21e9d487bc8923c3c4ec120f0050b45dbd7",
    "right_battery_roof.stl": "b443807eaa0eec3b982079e0512b66d593e555bd1848d8c19865fdfb875cb874",
    "right_foot.stl": "dc44b3db267078dc4bb4532be365d291f2bbc3273abb42aa6fdf7a4f0d2041ba",
    "right_plate.stl": "0ead5df4f8fe5d5f75ed66dda3b05741c6e4b359c223ae69a4ff5acd1d0d02b4",
}
PROJECTS_CHANGED = {
    "01a_left_case.3mf": "52811bfc98967371d8c339f3d9590e69d6cd05ee26c76226da458bae6152b67d",
    "01b_right_case.3mf": "42fcbc928498f76c9b0a59ebd619e842a1c53e38f610349c1f40020238709a86",
    "02a_left_plate.3mf": "55a12990452b116ec1f7c3c0653f79c00da4f5f51721d3d7522d6513856260b6",
    "02b_right_plate.3mf": "e66716f18c553863a4e7b9db62fef90e71b47919d32d257b620ed4c78f929dd6",
    "03a_left_bottom.3mf": "7229bacbd02ac164d65b68f3b81abe26772f08cf023faa53193b630d23a908b6",
    "03b_right_bottom.3mf": "6c0414a3e317c8bfbd514d66e70de90b0143e39d6b7e9e9e5314ccb6abf58749",
    "03c_battery_parts.3mf": "9831d775b5bd285a3f46d83559e69aa1f4e8539d04536dbbc4aef8e99321aebb",
    "04a_left_corner_module.3mf": "a272bdd4434eced456a69a0558be37218214596885a3c88bb69c58b2b734ba86",
    "04b_left_corner_bezel.3mf": "cabdd75ffc4aee3067d2c48147be5de01c839263ebcf6501e18f94c5610e7d4a",
    "04c_small_parts.3mf": "2e71475dc6b52c89f585c1debeb3cb8dc109df170afa77a5cc4b8f61360b5084",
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


def check_upper(old, new, side):
    """Preserve all three silhouettes and the mating face outside the changed bosses."""
    import numpy as np
    import shapely
    import trimesh

    def shapes(data):
        mesh = trimesh.load(io.BytesIO(data), file_type="stl")
        triangles = mesh.triangles
        bed = triangles[np.all(abs(triangles[:, :, 2]) < 1e-5, axis=1)]
        yield shapely.union_all(shapely.polygons(bed[:, :, :2]))
        for axis in range(3):
            front = triangles[mesh.face_normals[:, axis] > 0]
            projected = shapely.union_all(shapely.polygons(np.delete(front, axis, axis=2)))
            yield shapely.Polygon(projected.exterior)

    a, b = shapes(old), shapes(new)
    changes = next(a) ^ next(b)
    sign = 1 if side == "left" else -1
    for x, y in DEFAULT.base_screws:
        changes -= shapely.Point(sign*x, y).buffer(1.88)
    if side == "left":
        # The two internal facet gussets now meet the bed 0.25 mm wider.
        changes -= shapely.box(76, -40, 88, -29)
        changes -= shapely.box(88, -29, 102, -12)
    if changes.area > .0005:
        raise ValueError(f"Mating face changed: {side}")
    for previous, current in zip(a, b, strict=True):
        # STL retriangulation splits one straight edge of the left shell.
        if (previous ^ current).area > .0005 or previous.hausdorff_distance(current) > .00001:
            raise ValueError(f"Silhouette changed: {side}")


def check_foot(old, new, side):
    """All removed material must lie in the new cutters. No added material."""
    import numpy as np
    import trimesh
    from manifold3d import Manifold, Mesh
    from omnis_case import assembly, battery, fasteners, geom, joint_checks

    def solid(data):
        mesh = trimesh.load(io.BytesIO(data), file_type="stl")
        part = Manifold(Mesh(np.float32(mesh.vertices), np.uint32(mesh.faces)))
        return part.mirror((1, 0, 0)) if side == "right" else part

    before, after = solid(old), solid(new)
    p = DEFAULT
    jobs = fasteners.joints(p, assembly.layout(p, side))
    cuts = [j.world(joint_checks.cutter(p, j)) for j in jobs if j.host == "foot"]
    cuts.extend(battery.pilot(x, y) for x, y, _ in battery.BOLTS)
    extra = abs((after - before).volume())
    lost = abs(((before - after) - geom.union_all(cuts)).volume())
    if max(extra, lost) >= .0005:
        raise ValueError(f"Change outside pilots: {side} +{extra} -{lost} mm³")


def verify_drum_changes(folder, names, changed):
    actual = set()
    for name in names:
        old = subprocess.check_output(["git", "show", f"{BEFORE_DRUM}:case/{folder.name}/{name}"], cwd=HERE.parent)
        if manifest.digest(folder / name) != hashlib.sha256(old).hexdigest():
            actual.add(name)
    if actual != changed:
        raise ValueError(f"Unexpected drum release delta: {sorted(actual ^ changed)}")
    print(f"{len(names - changed)} {folder.name} identical to {BEFORE_DRUM}")


def verify(folder, repeat):
    public_sources()
    if repeat.resolve() == folder.resolve():
        raise ValueError("別の出力先でビルドし直してください")
    _, p, files = manifest.load_intact_set(folder, None, None)
    expected = set(files.values())
    if p != DEFAULT or len(expected) != 28:
        raise ValueError("既定値の28点が必要です")
    verify_drum_changes(folder, expected, {"left_corner_module.stl", "left_control_frame.stl",
                                           "left_wheel.stl", "left_encoder_retainer.stl"})
    for path in (folder, repeat):
        if {file.name for file in path.iterdir()} != expected | {manifest.NAME}:
            raise ValueError(f"{path} のファイル一覧が一致しません")
        if set(manifest.registered(path)) != expected:
            raise ValueError(f"{path} の登録が本番部品と一致しません")
    for name in sorted(expected | {manifest.NAME}):
        if manifest.digest(folder / name) != manifest.digest(repeat / name):
            raise ValueError(f"再生成した {name} が一致しません")

    if json.loads((folder / manifest.NAME).read_text()).get("code_digest") != manifest.code_digest():
        raise ValueError("Stale geometry code digest")
    for name in sorted(expected):
        original = subprocess.check_output(["git", "show", f"{BASE}:case/stl/{name}"], cwd=HERE.parent)
        digest = hashlib.sha256(original).hexdigest()
        data = (folder / name).read_bytes()
        side = name.split("_")[0]
        if name.endswith("_base.stl"):
            check_upper(original, data, side)
        if name.endswith("_foot.stl"):
            check_foot(original, data, side)
        if manifest.digest(folder / name) != PILOTS.get(name, digest):
            raise ValueError(f"Unexpected release mesh: {name}")
    print(f"{len(expected - PILOTS.keys())} STL identical to {BASE}, "
          f"upper silhouettes and feet outside pilots unchanged, build.json and STL reproducible, "
          f"fingerprint {manifest.fingerprint(folder, files)}")


def verify_projects(repeat):
    from build_3mf import PLATES, PROJECTS, check_project

    if repeat.resolve() == PROJECTS.resolve():
        raise ValueError("Supply an independent 3MF build")
    expected = {f"{name}.3mf" for name in PLATES}
    verify_drum_changes(PROJECTS, expected, {"04a_left_corner_module.3mf", "04b_left_corner_bezel.3mf",
                                            "04c_small_parts.3mf"})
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
        baseline = PROJECT_BASE if name == "06_keycaps" else BASE
        original = subprocess.check_output(["git", "show", f"{baseline}:case/3mf/{path.name}"], cwd=HERE.parent)
        if name != "06_keycaps":
            if manifest.digest(path) != PROJECTS_CHANGED.get(path.name, hashlib.sha256(original).hexdigest()):
                raise ValueError(f"Unexpected project change: {path.name}")
            continue
        # check_project validates each painted face. All other bytes of every
        # member, including vertices, placements and settings, must be unchanged.
        with zipfile.ZipFile(io.BytesIO(original)) as old, zipfile.ZipFile(path) as new:
            if old.namelist() != new.namelist():
                raise ValueError("Keycap project members changed")
            for member in new.namelist():
                data = new.read(member)
                if member.startswith("3D/Objects/"):
                    data = re.sub(rb'(<triangle) paint_seam="[48]"', rb'\1', data)
                if data != old.read(member):
                    raise ValueError(f"Unexpected change beyond paint_seam: {member}")
    print(f"{len(expected)} unsliced projects reproducible, keycap seam paint checked against {PROJECT_BASE}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repeat", type=Path)
    parser.add_argument("--projects", type=Path, help="also compare with an independent 3MF build")
    args = parser.parse_args()
    verify(HERE / "stl", args.repeat)
    if args.projects:
        verify_projects(args.projects)
