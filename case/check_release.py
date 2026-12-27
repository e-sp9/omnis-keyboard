"""Check the REV.0 production meshes against Git and independent STL and 3MF builds."""

import argparse
import hashlib
import io
import json
import re
import subprocess
from pathlib import Path

from omnis_case import manifest
from omnis_case.params import DEFAULT

BEFORE_FOAM = "7e101d8607d8c33565f2f40975913d64efae575d"
BEFORE_STAGGER = "d5f379f6411e5ca4c4ae03d49da5befc0ad27873"
BASE = "05f357488899b48a23857ff6785f91261a46df5a"
BEFORE_CLAMP = "a4824cc11e3cc2287dc44213d9c691585c4da6ae"
ADDED = {"keycap_click.stl"}
PILOTS = {
    "left_corner_clamp.stl": "b8fe86b48e478d36d89429130c4eb33b6faf7ef5c4345b029c71bf4d8a71d5f9",
    "keycap_click.stl": "1740f5840aa2ec9306831ef1264aa8027df178c788ef9955a102642fd23145be",
    "keycap_thumb_main.stl": "182d01cb533c07b33dfab3a43ab5531f15051747534cfdb78457e44b61d736ae",
    "keycap_voice.stl": "3cc8925debf298f8fec7b92ea152fc0c24d57c5ca6e6775cb8be573256c489ff",
    "left_base.stl": "01c547c6917541ca19c2ad1114241c9b8d25d285212ee365f1c6fba1800f8bb1",
    "left_control_frame.stl": "bcda726ac52c7278472f6daf7ca00e7e94cdb9e7ebab2a87b6afca8b57648ab7",
    "left_corner_module.stl": "84d30b751a88af9819187b847e048d31346572180b08978f46cb9d69cf96282a",
    "left_encoder_retainer.stl": "655d325b2b3c2d142381a2f60d082f59ea381a6d20994d0857f049908de488bf",
}
PROJECTS_CHANGED = {
    "01a_left_case.3mf": "f438b38f0cc2b47795fceb35888f10c2683f0dfc1ccd923937465f133386a325",
    "04a_left_corner_module.3mf": "5509c85d9052ccfa732badc2310b6bd5ce00a6cdfa6fb911252dfe60e91facc3",
    "04b_left_corner_bezel.3mf": "2eb651d3fb7172d2424e74502acb2892525b9f11b03e507f5a160a67a7dc5dc1",
    "04c_small_parts.3mf": "3b57245809e2237f4a98e92741eb5257c67e1a4dd8e51cae3992069e88307a04",
    "06_keycaps.3mf": "bda938fad735f2ffe1fd89514aae4485feda58df83f663f48f393d60077316b6",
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
    """Check the mating face and the silhouette outside the raised left bezel land."""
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
        if side == "left":
            from omnis_case import assembly, control_frame
            import build

            land = control_frame.apron(DEFAULT, assembly.layout(DEFAULT, side))
            mesh = build.to_trimesh(land.translate((0, 0, -DEFAULT.foot_h)))
            front = mesh.triangles[mesh.face_normals[:, axis] > 0]
            patch = shapely.union_all(shapely.polygons(np.delete(front, axis, axis=2))).buffer(.00001)
            previous, current = previous - patch, current - patch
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


def verify_corner_changes(folder, names, changed, *, added=frozenset(), removed=frozenset(), base=BASE):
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
    if p != DEFAULT or len(expected) != 29:
        raise ValueError("既定値の29点が必要です")
    verify_corner_changes(folder, expected, PILOTS.keys() - ADDED, added=ADDED)
    verify_corner_changes(folder, expected, {"left_corner_clamp.stl"}, base=BEFORE_CLAMP)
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
    verify_corner_changes(PROJECTS, expected, PROJECTS_CHANGED.keys())
    verify_corner_changes(PROJECTS, expected, {"04c_small_parts.3mf"}, base=BEFORE_CLAMP)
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
        if path.name in PROJECTS_CHANGED and manifest.digest(path) != PROJECTS_CHANGED[path.name]:
            raise ValueError(f"Unexpected release project: {name}")
    print(f"{len(expected)} unsliced projects reproducible, changed project hashes checked against the release")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repeat", type=Path)
    parser.add_argument("--projects", type=Path, help="also compare with an independent 3MF build")
    args = parser.parse_args()
    verify(HERE / "stl", args.repeat)
    if args.projects:
        verify_projects(args.projects)
