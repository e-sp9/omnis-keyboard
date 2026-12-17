"""同じカメラで底面、斜光、開閉と断面を描く。"""
import io
import subprocess
from pathlib import Path
from functools import lru_cache

import trimesh
from manifold3d import Mesh

import numpy as np
from PIL import Image
from manifold3d import Manifold

from . import assembly, door, fasteners, geom, shell
from .section_views import words


def sheet(panels, columns):
    w, h = panels[0][1].size
    paper = Image.new("RGB", (columns * (w + 4) - 4, (len(panels) // columns) * (h + 54)), "#efeeeb")
    for i, (caption, image) in enumerate(panels):
        x, y = i % columns * (w + 4), i // columns * (h + 54)
        paper.paste(image, (x, y))
        words(paper, (x + 20, y + h + 12), caption, 23)
    return paper


def render(p, stl, reference, shoot, spp, save):
    from check import load_manifold

    f = door.frame(p)
    lid = door.from_print(p, load_manifold(stl / "battery_door.stl")[1])
    magnets = door.magnets(p)

    @lru_cache
    def base(side, old):
        name = side + "_foot.stl"
        if old and reference is None:
            # Keep the comparison reproducible after rebuilding stl/ on this branch.
            data = subprocess.check_output(["git", "show", "cb372be:case/a/stl/" + name],
                                           cwd=Path(__file__).resolve().parent)
            mesh = trimesh.load(io.BytesIO(data), file_type="stl")
            return Manifold(Mesh(np.asarray(mesh.vertices, dtype=np.float32),
                                 np.asarray(mesh.faces, dtype=np.uint32)))
        return load_manifold(Path(reference if old else stl) / name)[1]

    def scene(side, old=False, angle=0, shift=0, drop=0, remove=False, empty=False, section=False):
        raw = base(side, old)
        lay = assembly.layout(p, side)
        dz = 0 if old else p.foot_extra
        dome = Manifold.sphere(1, 64).trim_by_plane((0, 0, -1), 0).scale((p.pad_d/2, p.pad_d/2, p.pad_h))
        pads = geom.union_all(dome.translate((*c, p.pad_pocket_depth - dz)) for c in shell.pad_centres(p, lay))
        socket = Manifold.cylinder(1.2, .866, .866, 6)
        bolts = geom.union_all(j.screw() - j.world(socket.translate((0, 0, j.grip + 1)))
                               for j in fasteners.joints(p, lay) if j.group == "底面")
        host = (raw.mirror((1, 0, 0)) if side == "right" else raw).translate((0, 0, -dz))
        items = [("host", "caps", host), ("pads", "wheel", pads), ("screws", "case", bolts)]
        if not old:
            items += [("box", "foot", door.holder(p)), ("strap", "wheel", door.strap_world(p))]
            if not empty:
                cell = door.cell(p, 14.5, 50.5, p.door_ribbon)
                tail = door.ribbon(p)
                items += [("aa", "case", cell), ("ribbon", "band", tail)]
            if not remove:
                items += [("door", "caps", door.tilt(p, lid, angle, shift, drop))]
            if section:
                items += [("fixed", "voice", magnets["base"]),
                          ("moving", "voice", door.tilt(p, magnets["lid"], angle, shift, drop))]
        out = []
        for name, mat, m in items:
            if section:
                m = m.trim_by_plane((0, -1, 0), -f.magnets[0])
                if m.is_empty():
                    continue
            if side == "right":
                m = m.mirror((1, 0, 0))
            out.append((side + name, mat, m.rotate((180, 0, 0)).translate((0, 0, 65-dz))))
        return out

    def photo(items, centre, eye, width, size, macro=False):
        if not macro:
            items = [(name, "panel" if mat == "caps" else mat, shape) for name, mat, shape in items]
        return shoot(items, np.add(centre, eye), centre, size, spp, ortho_width=width, desk="bed",
                     exposure=1.25 if macro else 1.5, grazing=macro)

    bottom, macro = [], []
    for old, label in ((True, "main"), (False, "横てこ")):
        pair = []
        for side, s in (("left", 1), ("right", -1)):
            items = scene(side, old)
            pair += [(n, mat, m.translate((-s*114, 0, 0))) for n, mat, m in items]
            macro.append((label + ("　左" if s == 1 else "　右"),
                          photo(items, (s*21, 1, 65), (85, -120, 144), 71, (880, 740), True)))
        bottom.append((label, photo(pair, (0, 4, 65), (0, -18, 500), 239, (1800, 800), True)))
    save(sheet(bottom, 1), "bottom.jpg")
    save(sheet(macro, 2), "grazing.jpg")
    steps = [("閉じたところ", {}), ("外側を押す　6°", dict(angle=6)), ("反対側が浮く　14°", dict(angle=p.door_tilt)),
             ("内へ 1.39 mm 寄せて外す", dict(angle=p.door_tilt, shift=door.RELEASE, drop=2)),
             ("帯をつまむ", dict(remove=True)), ("電池を外したところ", dict(remove=True, empty=True))]
    frames = [(label, photo(scene("left", **state), (22, 1, 65), (108, -65, 90), 76, (790, 615)))
              for label, state in steps]
    save(sheet(frames, 3), "opening.jpg")
    cut = [(label, photo(scene("left", section=True, angle=deg), (20, 15, 59), (0, -200, 15), 46, (1120, 660)))
           for label, deg in (("閉　銅色は封入した磁石", 0), ("開　14°", p.door_tilt))]
    save(sheet(cut, 1), "section.jpg")
    exploded = scene("left", angle=p.door_tilt, shift=door.RELEASE, drop=15)
    separated = [(n, mat, m.translate((0, 0, 20)) if n in ("leftaa", "leftribbon") else
                  m.translate((-21, 0, -80)).rotate((0, -100, 0)).translate((18, 0, 107)) if n == "leftdoor" else m) for n, mat, m in exploded]
    save(photo(separated, (21, 1, 84), (180, -62, 86), 99, (1520, 1290)), "exploded.jpg")
