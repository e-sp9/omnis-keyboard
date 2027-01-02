"""Check the REV.0 production meshes against Git and independent STL and 3MF builds."""

import argparse
import hashlib
import io
import json
import subprocess
from pathlib import Path

import keycap_tray as tray
from omnis_case import manifest
from omnis_case.params import DEFAULT

BEFORE_POWER = "546d7460b0c5bd5ea461650d618b97e5f72f29ab"
POWER_MESH = {
    "left_foot.stl": "62af693ef3010b033fd577373b771b968b0591b9909a7d175ed464cd33b70984",
    "right_foot.stl": "2c1ce9dd6899aa36820ef967d0067620a7dfeb38865096a407ff43900d76b050",
    "rear_switch_slider.stl": "8a424a3b0d1b94db267d80cb24438f1a793588045141000d6f7c4197db231a83",
}
POWER_PROJECT = {
    "03a_left_bottom.3mf": "e4d90263bb56cb4f02d8aad6ac5629228de985969afc8707dd3d467f18e8cfea",
    "03b_right_bottom.3mf": "24b6c7c5498039ca5bb79019c4cb9fe6824b142c0605495bdc22c6ecc29af727",
    "04c_small_parts.3mf": "d9da800813a8e7ee21d818b7867fffffef5d70cac9e7cbb507fe80ab6b1512a1",
}
BEFORE_KEEPER = "75d37c6ebaef37c5f28dcf9c63c18c4624a507ef"
KEEPER_MESH = {"right_ball_keeper.stl": "103ea851c478104f7d0d6f00249ad716094aaed4de37230e078176b286edcbba"}
BEFORE_CUP = "1eb49eff798849adcb6a589c8a3a32541576f5be"
CUP_MESH = {"right_ball_cup.stl": "a8f9dd98f1c64dba7c6c67253f49e7399190dcced8d0cf364a2126ad0be8e3ce"}
CUP_PROJECT = {"05_right_trackball.3mf": "e2c13c3b62dc3ecbdc1c162e9b618ca0e22b077aa0264ce47da32ddf88d692c1"}
BEFORE_FOAM = "7e101d8607d8c33565f2f40975913d64efae575d"
BEFORE_STAGGER = "d5f379f6411e5ca4c4ae03d49da5befc0ad27873"
BASE = "5cb43a36fb1434138812bf6664a710da1dc63324"
PILOTS = {
    "keycap_1u.stl": "4267ebafb624d6a7e7ca1d2d335e7cc53755565664f9341d5eb830f1b35a7c86",
    "keycap_home.stl": "e43a81bc315fcc9802517cb209b0858a4448da04d7abb8ca48ce179219a8021a",
    "keycap_macro.stl": "09f6d48d8830e7f248e59b619908670718b8b53023d67a1e8cdbe4c54b7324ad",
    "keycap_thumb_main.stl": "a82415c810d591d58d561f0fde202b5ef89f85699c8587fc4d96bb4377ba2200",
    "keycap_thumb_sub.stl": "e05b5759a01685c2ce9c140d568147fd6b70530b0995ba3d2ae61bf5ad18d1d0",
    "keycap_voice.stl": "ff0046c34e34b4836a4e001d457233a6f649cca88f9a9973c32e363374891414",
}
PROJECTS_CHANGED = {
    "06_keycaps.3mf": "3b99307fdbf899e1b2c382572cddd32bf8cfd625eeb4817f856da45686dbc080",
}
BEFORE_SKIRTS = "ed4c9a800d0c8b595afa096cfeba07f159788a1b"
BEFORE_BARS = "4f52d5ee817df707ec616d21e366585a609e9e81"
BARS = {"keycap_voice.stl", "keycap_macro.stl"}
BEFORE_LOCK = "294db3a10af4eadc9566cbd5f941953a741aa57f"
BEFORE_CORNER_PINS = "1d0c57a074cfddd33b27ae1bfbcc918cb9a0faa0"
BEFORE_LOCATORS = "0ae82d666432122387869d25aa0e4a6fa9243699"
LOCATOR_MESHES = {
    "left_control_frame.stl": "01a1ebfd2f67ce1adb1d9c88170baff9d868a1f50e8d6818c1642a72e4664fb8",
    "left_corner_bridge.stl": "aad11072e74754ff4515132c1e561f3ba7e434e5333056fa7bf427f81773f019",
    "left_corner_latch.stl": "d345a0cd62430a7ea89ddea0f28ef5a99b31909afe92577c268e1d3e86aa6671",
    "left_corner_module.stl": "90544e10c0f4433f92a27e5bbf103c8c1019b113d9bc9fa4d02b1a8431e27bb4",
    "left_encoder_retainer.stl": "02f6886fdf5f28ed9b22c08c7b5db38c0d257171624ae96d703b255a320bfeb7",
    "plate_key.stl": "f6ecada6008333227298c0d9a379d8020003ca9d6a33ed89d0b4f357a8f6b302",
}
LOCATOR_PROJECTS = {
    "04a_left_corner_module.3mf": "fd222dcf573483e17616bf4a7e2f5ccaffcf1239e148f7e2434f4845f352b3bd",
    "04b_left_corner_bezel.3mf": "c1cb22c01ec9680099d7a8f1e976488ac361893545177eb58320245b9dd0afff",
    "04c_small_parts.3mf": "cd6bc0901963b012cb6bc08e7494f43282dcbd53e251b8124805e703e9fb12bc",
}
BEFORE_LOGO = "bcc8c6a22ad59f5c52db79cac6b0812d2038ed8b"
LOGO_MESH = {
    "left_battery_cap.stl": "3f425dfc7b84b125d53b553f9352f913b369869b48ae748b0fc77ae29e1cfbec",
}
LOGO_PROJECT = {
    "03c_battery_parts.3mf": "ac7ce524db93e012a3bc35f42a65e2dc8928e25d617f14b0eb46890bbd691162",
}
HERE = Path(__file__).resolve().parent


def public_sources():
    from public_content import check_tracked

    if any(path.is_dir() for path in HERE.glob("keycap_*")):
        raise ValueError("Unexpected prototype directory")
    check_tracked(HERE.parent)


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


def check_marked_foot(old, new, side):
    """Compare the complete solid to the previous release with only the marks cut."""
    import numpy as np
    import trimesh
    from manifold3d import Manifold, Mesh
    from omnis_case import rear

    def solid(data):
        mesh = trimesh.load(io.BytesIO(data), file_type="stl")
        return Manifold(Mesh(np.float32(mesh.vertices), np.uint32(mesh.faces)))

    expected = rear.marked(DEFAULT, solid(old), side + "_foot")
    actual = solid(new)
    if abs((actual - expected).volume()) + abs((expected - actual).volume()) >= .0005:
        raise ValueError(f"Unexpected change outside power marks: {side}")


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
    import rev0
    rev0.verify()
    public_sources()
    if repeat.resolve() == folder.resolve():
        raise ValueError("別の出力先でビルドし直してください")
    _, p, files = manifest.load_intact_set(folder, None, None)
    expected = set(files.values())
    if p != DEFAULT or len(expected) != 31:
        raise ValueError("既定値の31点が必要です")
    import render
    render.parts_items(p, folder, files)
    render.check_exploded(p, folder, files)
    import tray_checks
    accessory = {f"{tray.PART}.stl"}
    tray_checks.load(folder)
    verify_corner_changes(folder, expected | accessory, CUP_MESH.keys(), added=KEEPER_MESH.keys(), base=BEFORE_KEEPER)
    released = KEEPER_MESH | PILOTS | LOCATOR_MESHES | CUP_MESH | LOGO_MESH | POWER_MESH
    verify_corner_changes(folder, expected | accessory, POWER_MESH.keys() | CUP_MESH.keys(), added=KEEPER_MESH.keys(), base=BEFORE_POWER)
    skirts = BARS | {"left_corner_module.stl"}
    verify_corner_changes(folder, expected | accessory, skirts | POWER_MESH.keys() | CUP_MESH.keys(), added=KEEPER_MESH.keys(), base=BEFORE_SKIRTS)
    recent = CUP_MESH.keys() | LOGO_MESH.keys() | POWER_MESH.keys()
    verify_corner_changes(folder, expected | accessory, LOGO_MESH.keys() | POWER_MESH.keys() | skirts | CUP_MESH.keys(), added=KEEPER_MESH.keys(), base=BEFORE_LOGO)
    verify_corner_changes(folder, expected | accessory, recent | skirts, added=KEEPER_MESH.keys(), base=BEFORE_CUP)
    added = KEEPER_MESH.keys() | {"left_corner_bridge.stl", "left_corner_latch.stl"}
    removed = {"left_corner_washer.stl"}
    verify_corner_changes(folder, expected | accessory, released.keys() - added, added=added | accessory, removed=removed)
    verify_corner_changes(folder, expected | accessory, (LOCATOR_MESHES.keys() | BARS | recent) - added,
                          base=BEFORE_LOCATORS, added=added, removed=removed)
    for base in (BEFORE_CORNER_PINS, BEFORE_LOCK):
        verify_corner_changes(folder, expected | accessory, {"left_corner_module.stl", "left_control_frame.stl"} | BARS | recent,
                              base=base, added=added, removed=removed)
    verify_corner_changes(folder, expected | accessory, {"left_corner_module.stl"} | BARS | recent, added=KEEPER_MESH.keys(), base=BEFORE_BARS)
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
            baseline = subprocess.check_output(["git", "show", f"{BASE}:case/foam/{path.name}"], cwd=HERE)
            if path.read_bytes() != foam.sheet(side, kind) or path.read_bytes() != baseline:
                raise ValueError(f"Stale foam template: {path}")
            for base in (BEFORE_CUP, BEFORE_LOGO, BEFORE_SKIRTS, BEFORE_POWER, BEFORE_KEEPER):
                prior = subprocess.check_output(["git", "show", f"{base}:case/foam/{path.name}"], cwd=HERE)
                if manifest.digest(path) != hashlib.sha256(prior).hexdigest():
                    raise ValueError(f"Changed foam template since {base}: {path}")
    for path in (folder, repeat):
        if {file.name for file in path.iterdir()} != expected | accessory | {manifest.NAME}:
            raise ValueError(f"{path} のファイル一覧が一致しません")
        if set(manifest.registered(path)) != expected:
            raise ValueError(f"{path} の登録が本番部品と一致しません")
    for name in sorted(expected | accessory | {manifest.NAME}):
        if manifest.digest(folder / name) != manifest.digest(repeat / name):
            raise ValueError(f"再生成した {name} が一致しません")

    if json.loads((folder / manifest.NAME).read_text()).get("code_digest") != manifest.code_digest():
        raise ValueError("Stale geometry code digest")
    for name in sorted(expected):
        if name in added:
            if manifest.digest(folder / name) != released[name]:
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
            prior = subprocess.check_output(["git", "show", f"{BEFORE_POWER}:case/stl/{name}"], cwd=HERE.parent)
            check_foot(original, prior, side)
            check_marked_foot(prior, data, side)
        if manifest.digest(folder / name) != released.get(name, digest):
            raise ValueError(f"Unexpected release mesh: {name}")
    print(f"{len(expected - released.keys())} STL identical to {BASE}, "
          f"upper silhouettes and feet outside the stagger changes checked, build.json and STL reproducible, "
          f"fingerprint {manifest.fingerprint(folder, files)}")


def verify_projects(repeat):
    from build_3mf import ACCESSORIES, PLATES, PROJECTS, check_project
    import tray_roads

    if repeat.resolve() == PROJECTS.resolve():
        raise ValueError("Supply an independent 3MF build")
    expected = {f"{name}.3mf" for name in PLATES}
    extra = {f"{name}.3mf" for name in ACCESSORIES}
    verify_corner_changes(PROJECTS, expected | extra, CUP_PROJECT.keys(), base=BEFORE_KEEPER)
    released = PROJECTS_CHANGED | LOCATOR_PROJECTS | CUP_PROJECT | LOGO_PROJECT | POWER_PROJECT
    verify_corner_changes(PROJECTS, expected | extra, POWER_PROJECT.keys() | CUP_PROJECT.keys(), base=BEFORE_POWER)
    skirts = {"04a_left_corner_module.3mf", "06_keycaps.3mf"}
    verify_corner_changes(PROJECTS, expected | extra, skirts | POWER_PROJECT.keys() | CUP_PROJECT.keys(), base=BEFORE_SKIRTS)
    recent = CUP_PROJECT.keys() | LOGO_PROJECT.keys() | POWER_PROJECT.keys()
    verify_corner_changes(PROJECTS, expected | extra, LOGO_PROJECT.keys() | POWER_PROJECT.keys() | skirts | CUP_PROJECT.keys(), base=BEFORE_LOGO)
    verify_corner_changes(PROJECTS, expected | extra, recent | skirts, base=BEFORE_CUP)
    verify_corner_changes(PROJECTS, expected | extra, released.keys(), added=extra)
    verify_corner_changes(PROJECTS, expected | extra, released.keys(), base=BEFORE_LOCATORS)
    for base in (BEFORE_CORNER_PINS, BEFORE_LOCK):
        verify_corner_changes(PROJECTS, expected | extra, released.keys(), base=base)
    verify_corner_changes(PROJECTS, expected | extra, {"04a_left_corner_module.3mf", "06_keycaps.3mf"} | recent,
                          base=BEFORE_BARS)
    if len(expected) != 12 or {part for items in PLATES.values() for part, _, _ in items} != set(manifest.PARTS):
        raise ValueError("Unexpected production set")
    for folder in (PROJECTS, repeat):
        if {file.name for file in folder.iterdir()} != expected | extra:
            raise ValueError(f"Unexpected project list: {folder}")
    for name, items in (PLATES | ACCESSORIES).items():
        path = PROJECTS / f"{name}.3mf"
        check_project(path, items)
        if manifest.digest(path) != manifest.digest(repeat / path.name):
            raise ValueError(f"3MF build differs: {path.name}")
        if path.name in released and manifest.digest(path) != released[path.name]:
            raise ValueError(f"Unexpected release project: {name}")
    tray_roads.mesh_check(PROJECTS / f"{tray.PROJECT}.3mf", HERE / "stl" / f"{tray.PART}.stl")
    print(f"{len(expected)} keyboard projects and {len(extra)} accessory reproducible, release hashes checked")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repeat", type=Path)
    parser.add_argument("--projects", type=Path, help="also compare with an independent 3MF build")
    args = parser.parse_args()
    verify(HERE / "stl", args.repeat)
    if args.projects:
        verify_projects(args.projects)
