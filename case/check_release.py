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
BEFORE_STAGGER = "d5f379f6411e5ca4c4ae03d49da5befc0ad27873"
BASE = "5683e62a17cd3dcb7e0ff4f87106f83f002fa33b"
PILOTS = {
    "left_base.stl": "bcb519bf5862f1c8755768ba404b6724a9b3b3d4527046e28d68d8446060e3ab",
    "left_battery_roof.stl": "4475427c738d5222288cd43d21c0a46adcb299822b07dd042232f78b7dc4a2dc",
    "left_control_frame.stl": "deb17fcab4a304a4a22baec2d321648563d3fe64699bac370fdc8f22f25c2626",
    "left_corner_module.stl": "5433aa23506118bc550077e966a69f4e5b46ac8d8c6e216444d455f5f564e8b0",
    "left_encoder_retainer.stl": "f4c305e05560ac1e30bcbc6bc130dfed3dce0ff5c5a79c6ad55a43c5b0f339d2",
    "left_foot.stl": "d15b1aaa24a41a77bcf321ccbb5b12759d8c95de5365f3e3a32414e8c3f8a633",
    "left_plate.stl": "f1552c9b83e4a7480808ba9ee8c41f92285e01b8c539658f7491dfe1e1c8d875",
    "left_wheel.stl": "e755e65d2eb643706f83a247df2fb045eec11eb81bc9820714c4582ca94def38",
    "right_base.stl": "27111c1353f1f01ad4b7f69a7a41cfcd596ebf8961110b01d8ce8ec6e6e7d510",
    "right_battery_roof.stl": "b443807eaa0eec3b982079e0512b66d593e555bd1848d8c19865fdfb875cb874",
    "right_foot.stl": "329c7653372653bdcdb1b7c631241b842463d928cd7025ecfc4e3c61ca9c68b9",
    "right_plate.stl": "8847f7ac0a554dc080b6fa21158c2f1da7ab0f372acbc2f6fa885328f22e0bcb",
}
PROJECTS_CHANGED = {
    "01a_left_case.3mf": "e5c328ce4297de5924fb6eb91a3799421cf8477bf0533bb64a98a7e8d94fb159",
    "01b_right_case.3mf": "091f8e342a16a12c8456ab7cba1e28e132b702ad5a2f69b3fb8e8ad480d0a213",
    "02a_left_plate.3mf": "af59ca7c1b47703decdf424ae0e3ac06faaf0f8b48365b7a5093156849f5af3c",
    "02b_right_plate.3mf": "be73d8cbaee54b6a14488e29ada477a8928448ad7a5b61c122a1c3ebdc0cca09",
    "03a_left_bottom.3mf": "deda2a05b2fc8a1887242dfc4c823bdb9864bede98d5e7b60b2fe7344da441fb",
    "03b_right_bottom.3mf": "d506fc24254e237a280599e5bebdaee64cdd0eadcc9e44da5ceaddc325965d80",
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
    """Only the outer rear bevel changes in plan. Also allow the low pad and deck boss at the seam."""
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
    sign = 1 if side == "left" else -1
    rear = shapely.box(-sign, 29, sign*20.5, 45)
    pad = shapely.box(0, 9.5, sign*9, 14)
    if ((next(a) ^ next(b)) - rear - pad).area > .0005:
        raise ValueError(f"Mating face changed: {side}")
    for axis, (previous, current) in enumerate(zip(a, b, strict=True)):
        if axis == 2:
            previous, current = previous - rear, current - rear
        if (previous ^ current).area > .0005 or previous.hausdorff_distance(current) > .00001:
            raise ValueError(f"Silhouette changed: {side}, axis {axis}")


def check_foot(old, new, side):
    """Only the rear bevel and the matching locating lips can change."""
    import numpy as np
    import trimesh
    from manifold3d import Manifold, Mesh
    from omnis_case import geom

    def solid(data):
        mesh = trimesh.load(io.BytesIO(data), file_type="stl")
        part = Manifold(Mesh(np.float32(mesh.vertices), np.uint32(mesh.faces)))
        return part.mirror((1, 0, 0)) if side == "right" else part

    before, after = solid(old), solid(new)
    zones = geom.box(-2, 20.5, 31, 45, -1, 7.1) + geom.box(1, 3, 9.5, 14, 5.6, 7.1)
    extra = abs(((after - before) - zones).volume())
    lost = abs(((before - after) - zones).volume())
    if max(extra, lost) >= .0005:
        raise ValueError(f"Change outside bevel and lips: {side} +{extra} -{lost} mm³")


def verify_stagger_changes(folder, names, changed):
    actual = set()
    for name in names:
        old = subprocess.check_output(["git", "show", f"{BEFORE_STAGGER}:case/{folder.name}/{name}"], cwd=HERE.parent)
        if manifest.digest(folder / name) != hashlib.sha256(old).hexdigest():
            actual.add(name)
    if actual != changed:
        raise ValueError(f"Unexpected stagger release delta: {sorted(actual ^ changed)}")
    print(f"{len(names - changed)} {folder.name} identical to {BEFORE_STAGGER}")


def verify(folder, repeat):
    public_sources()
    if repeat.resolve() == folder.resolve():
        raise ValueError("別の出力先でビルドし直してください")
    _, p, files = manifest.load_intact_set(folder, None, None)
    expected = set(files.values())
    if p != DEFAULT or len(expected) != 28:
        raise ValueError("既定値の28点が必要です")
    verify_stagger_changes(folder, expected, {
        f"{side}_{part}.stl" for side in ("left", "right") for part in ("base", "plate", "foot")
    })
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
        if name.endswith(("_base.stl", "_foot.stl")):
            original = subprocess.check_output(["git", "show", f"{BEFORE_STAGGER}:case/stl/{name}"], cwd=HERE.parent)
        if name.endswith("_base.stl"):
            check_upper(original, data, side)
        if name.endswith("_foot.stl"):
            check_foot(original, data, side)
        if manifest.digest(folder / name) != PILOTS.get(name, digest):
            raise ValueError(f"Unexpected release mesh: {name}")
    print(f"{len(expected - PILOTS.keys())} STL identical to {BASE}, "
          f"upper silhouettes and feet outside the stagger changes checked, build.json and STL reproducible, "
          f"fingerprint {manifest.fingerprint(folder, files)}")


def verify_projects(repeat):
    from build_3mf import PLATES, PROJECTS, check_project

    if repeat.resolve() == PROJECTS.resolve():
        raise ValueError("Supply an independent 3MF build")
    expected = {f"{name}.3mf" for name in PLATES}
    verify_stagger_changes(PROJECTS, expected, {
        "01a_left_case.3mf", "01b_right_case.3mf", "02a_left_plate.3mf", "02b_right_plate.3mf",
        "03a_left_bottom.3mf", "03b_right_bottom.3mf",
    })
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
