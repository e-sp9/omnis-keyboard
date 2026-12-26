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

BEFORE_FOAM = "7e101d8607d8c33565f2f40975913d64efae575d"
BEFORE_STAGGER = "d5f379f6411e5ca4c4ae03d49da5befc0ad27873"
BEFORE_CORNER = "fa40d95c8480f2b9a71eaff93a63805e074cb31c"
BASE = "5683e62a17cd3dcb7e0ff4f87106f83f002fa33b"
ADDED = {"keycap_voice.stl", "left_wheel_journal.stl"}
PILOTS = {
    "keycap_voice.stl": "66644baa17157dd66f8b18ecc0949a7145649c2204eeb8c508bd05afab9454e3",
    "left_wheel_journal.stl": "cac4cf76b575087134599fbd54f184308b99d0652d987775184c837a04d2d3af",
    "left_base.stl": "bcb519bf5862f1c8755768ba404b6724a9b3b3d4527046e28d68d8446060e3ab",
    "left_battery_roof.stl": "4475427c738d5222288cd43d21c0a46adcb299822b07dd042232f78b7dc4a2dc",
    "left_control_frame.stl": "072fc48d8b8b497b7ed2a64342bff368f01d4d9454c2f27bc62471f359051dce",
    "left_corner_module.stl": "74019a8bfb9d2602fc533816188c2527877ace2a9d7be627aeaf57f7efa492de",
    "left_encoder_retainer.stl": "f4ebaa8c4310580859eb4f74378f0f3a4cbd0bcabf05f08766216de464022551",
    "left_foot.stl": "d15b1aaa24a41a77bcf321ccbb5b12759d8c95de5365f3e3a32414e8c3f8a633",
    "left_plate.stl": "c73763e8261a03c0a5e71a12ec4fb63c34472f1363f4aff7b5e70c335f91b179",
    "left_wheel.stl": "2246f3d4b3935b625e727dff4a929528555daf69f2a6ff5ae08b50c8510feb42",
    "right_base.stl": "27111c1353f1f01ad4b7f69a7a41cfcd596ebf8961110b01d8ce8ec6e6e7d510",
    "right_battery_roof.stl": "b443807eaa0eec3b982079e0512b66d593e555bd1848d8c19865fdfb875cb874",
    "right_foot.stl": "329c7653372653bdcdb1b7c631241b842463d928cd7025ecfc4e3c61ca9c68b9",
    "right_plate.stl": "093ad6c322916734db050b411adcf43b19533dbbde57163fddd138bce83f2410",
}
PROJECTS_CHANGED = {
    "01a_left_case.3mf": "e5c328ce4297de5924fb6eb91a3799421cf8477bf0533bb64a98a7e8d94fb159",
    "01b_right_case.3mf": "091f8e342a16a12c8456ab7cba1e28e132b702ad5a2f69b3fb8e8ad480d0a213",
    "02a_left_plate.3mf": "5ad93faa78f167283913f9f584aeb08f3dc9df437a5764e93669176630289805",
    "02b_right_plate.3mf": "756edca79e901285cb52aa269562ab1edac2aa16ccabfc69508d4e746f347595",
    "03a_left_bottom.3mf": "deda2a05b2fc8a1887242dfc4c823bdb9864bede98d5e7b60b2fe7344da441fb",
    "03b_right_bottom.3mf": "d506fc24254e237a280599e5bebdaee64cdd0eadcc9e44da5ceaddc325965d80",
    "03c_battery_parts.3mf": "9831d775b5bd285a3f46d83559e69aa1f4e8539d04536dbbc4aef8e99321aebb",
    "04a_left_corner_module.3mf": "d782fb01fd92e2524d92f25b2d247c2c314f97363410bf9a1b6bd0d03182218d",
    "04b_left_corner_bezel.3mf": "d7d9fee4a8b6b1474575c877230b14d96c0a4338cadad1f46f5810a39e722514",
    "04c_small_parts.3mf": "15c8c89982fe99a09de4d07d7d1ccd04cfca178d837b68291b77131d5e677bc8",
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


def verify_corner_changes(folder, names, changed, *, added=frozenset(), removed=frozenset(), base=BEFORE_CORNER):
    tree = f"{base}:case/{folder.name}"
    old_names = subprocess.check_output(["git", "ls-tree", "--name-only", tree], cwd=HERE.parent, text=True)
    previous = {n for n in old_names.splitlines() if n.endswith("." + folder.name)}
    if names - previous != added or previous - names != removed:
        raise ValueError(f"Unexpected changes in file names: {sorted(names ^ previous)}")
    actual = set()
    for name in names & previous:
        old = subprocess.check_output(["git", "show", f"{tree}/{name}"], cwd=HERE.parent)
        if manifest.digest(folder / name) != hashlib.sha256(old).hexdigest():
            actual.add(name)
    if actual != changed:
        raise ValueError(f"Unexpected corner release delta: {sorted(actual ^ changed)}")
    print(f"{len(names - added - changed)} {folder.name} identical to {base}")


def verify(folder, repeat):
    public_sources()
    if repeat.resolve() == folder.resolve():
        raise ValueError("別の出力先でビルドし直してください")
    _, p, files = manifest.load_intact_set(folder, None, None)
    expected = set(files.values())
    if p != DEFAULT or len(expected) != 28:
        raise ValueError("既定値の28点が必要です")
    verify_corner_changes(folder, expected, {"left_corner_module.stl", "left_control_frame.stl",
                                             "left_wheel.stl", "left_encoder_retainer.stl"},
                          added=ADDED, removed={"keycap_click.stl"})
    verify_corner_changes(folder, expected, {"left_wheel_journal.stl"}, base="c889ed7c")
    # Recreate the exact former STLs before using their solids as the datum in check.py.
    import build
    from omnis_case import assembly, foam, geom, plate
    for side in assembly.SIDES:
        raw = plate.uncut(p, assembly.layout(p, side)).translate((0, 0, p.seat_t))
        raw = geom.weld(raw if side == "left" else raw.mirror((1, 0, 0)))
        old = subprocess.check_output(["git", "show", f"{BEFORE_FOAM}:case/stl/{side}_plate.stl"], cwd=HERE)
        if build.to_trimesh(raw).export(file_type="stl") != old:
            raise ValueError(f"Changed {side} reference plate")
        for kind in foam.KINDS:
            path = foam.FOLDER / f"{side}_{kind}.svg"
            if path.read_bytes() != foam.sheet(side, kind):
                raise ValueError(f"Stale foam template: {path}")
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
        if name in ADDED:
            if manifest.digest(folder / name) != PILOTS[name]:
                raise ValueError(f"Unexpected new mesh: {name}")
            continue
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
    verify_corner_changes(PROJECTS, expected, {"04a_left_corner_module.3mf", "04b_left_corner_bezel.3mf",
                                              "04c_small_parts.3mf", "06_keycaps.3mf"})
    verify_corner_changes(PROJECTS, expected, {"04c_small_parts.3mf"}, base="c889ed7c")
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
        baseline = BEFORE_CORNER if name == "06_keycaps" else BASE
        original = subprocess.check_output(["git", "show", f"{baseline}:case/3mf/{path.name}"], cwd=HERE.parent)
        if name != "06_keycaps":
            if manifest.digest(path) != PROJECTS_CHANGED.get(path.name, hashlib.sha256(original).hexdigest()):
                raise ValueError(f"Unexpected project change: {path.name}")
            continue
        # The two thumb meshes move up one object ID when the wide click key is retired.
        import xml.etree.ElementTree as ET

        def meshes(project):
            return [ET.tostring(ET.fromstring(project.read(m)).find(".//{*}mesh"))
                    for m in sorted(project.namelist()) if m.startswith("3D/Objects/")]

        with zipfile.ZipFile(io.BytesIO(original)) as old, zipfile.ZipFile(path) as new:
            before, after = meshes(old), meshes(new)
            if len(after) != len(manifest.CAPS) or after[:-1] != before[:2] + before[3:]:
                raise ValueError("Retained keycap mesh or seam paint changed")
    print(f"{len(expected)} unsliced projects reproducible, keycap meshes checked against {BEFORE_CORNER}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repeat", type=Path)
    parser.add_argument("--projects", type=Path, help="also compare with an independent 3MF build")
    args = parser.parse_args()
    verify(HERE / "stl", args.repeat)
    if args.projects:
        verify_projects(args.projects)
