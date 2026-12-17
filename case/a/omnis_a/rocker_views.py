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

    @lru_cache
    def interior(side):
        parts = assembly.half(p,side,knurl=False)
        return [("board","foot",parts["main_pcb"]),("base","case",parts["base"])]

    def scene(side, old=False, angle=0, drop=0, remove=False, empty=False, section=None, cell_pose=None):
        raw = base(side, old)
        lay = assembly.layout(p, side)
        dz = 0 if old else p.foot_extra
        dome = Manifold.sphere(1, 64).trim_by_plane((0, 0, -1), 0).scale((p.pad_d/2, p.pad_d/2, p.pad_h))
        pads = geom.union_all(dome.translate((*c, p.pad_pocket_depth - dz)) for c in shell.pad_centres(p, lay))
        socket = Manifold.cylinder(1.2, .866, .866, 6)
        bolts = geom.union_all(j.screw() - j.world(socket.translate((0, 0, j.grip + 1)))
                               for j in fasteners.joints(p, lay) if j.group == "底面")
        host = (raw.mirror((1, 0, 0)) if side == "right" else raw).translate((0, 0, -dz))
        items = [("host", "panel", host), ("pads", "rubber", pads), ("screws", "case", bolts)]
        if section is None:
            items += interior(side)
        if not old:
            items += [("box", "foot", door.holder(p)), ("strap", "wheel", door.strap_world(p)),
                      ("return","rubber",door.buffer(p,angle,drop if not remove else 4))]
            if not empty:
                cell = door.cell(p, 14.5, 50.5, p.door_ribbon)
                tail = door.ribbon(p)
                if cell_pose:
                    cell, tail = [door.exchange(p,m,*cell_pose) for m in (cell,tail)]
                items += [("aa", "case", cell), ("ribbon", "band", tail)]
            if not remove:
                items += [("door", "band" if section is not None else "panel", door.moving(p, lid, angle, drop))]
        out = []
        for name, mat, m in items:
            if section is not None:
                m = m.trim_by_plane((0, -1, 0), -section)
                if m.is_empty():
                    continue
            if side == "right":
                m = m.mirror((1, 0, 0))
            out.append((side + name, mat, m.rotate((180, 0, 0)).translate((0, 0, 65-dz))))
        return out

    def photo(items, centre, eye, width, size, macro=False):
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
    steps = [("閉位置", {}), ("ゴム足に近い縁を押す　3°", dict(angle=3)),
             ("歯が段を越える　7°", dict(angle=7)),
             ("反対の縁が浮く　14°", dict(angle=p.door_tilt)),
             ("浮いた縁の側へ斜めに引き上げる", dict(angle=p.door_tilt,drop=2)),
             ("蓋を外す", dict(angle=p.door_tilt,drop=8)),
             ("二本の帯をつなぐ中央の縁をつまむ", dict(remove=True,cell_pose=(0,0,0))),
             ("負極へ少し寄せ、水平に持ち上げる", dict(remove=True,cell_pose=(.25,0,5))),
             ("両端をそろえたまま抜く", dict(remove=True,cell_pose=(.25,0,20))),
             ("電池を抜いたところ", dict(remove=True,empty=True))]
    frames = [(label, photo(scene("left", **state), (22, 1, 65), (108, -65, 90), 76, (790, 615)))
              for label, state in steps]
    save(sheet(frames, 2), "opening.jpg")
    cut = []
    for y, part in ((f.dogs[0],"歯と段"),(f.cy,"戻し材"),(f.y1-.38,"前後の支点")):
        for deg in (0,3,p.door_tilt):
            cut.append((f"{part}　{deg:g}°", photo(scene("left",section=y,angle=deg),
                        (20,0,59.2),(0,-200,3),39,(804,440))))
    save(sheet(cut, 3), "section.jpg")
    exploded = scene("left", angle=p.door_tilt, drop=15)
    separated = [(n, mat, m.translate((0, 0, 20)) if n in ("leftaa", "leftribbon") else
                  m.translate((-21, 0, -80)).rotate((0, -100, 0)).translate((18, 0, 107)) if n == "leftdoor" else m) for n, mat, m in exploded]
    save(photo(separated, (21, 1, 84), (180, -62, 86), 99, (1520, 1290)), "exploded.jpg")

    # 同じ机に置き、直交投影の幅と注視点をそろえる。銀ケースより上は共通。
    from render import populated, GROUP_MATERIAL
    halves = {side:populated(p,side,look=True) for side in assembly.SIDES}
    seats, profiles = [], []
    for old,label in ((True,"main"),(False,"横てこ")):
        dz = 0. if old else p.foot_extra
        pair = []
        for hand in assembly.SIDES:
            lay = assembly.layout(p,hand)
            parts = dict(halves[hand])
            del parts["battery"]
            if old:
                foot = base(hand,True)
                if hand=="right":
                    foot = foot.mirror((1,0,0))
                dome = Manifold.sphere(1,64).trim_by_plane((0,0,-1),0).scale((p.pad_d/2,p.pad_d/2,p.pad_h))
                parts["foot"] = foot
                parts["domes"] = geom.union_all(dome.translate((*c,p.pad_pocket_depth))
                                                      for c in shell.pad_centres(p, lay))
            group = [(hand+n,GROUP_MATERIAL[n],m.translate((0,0,p.pad_lift+dz))) for n,m in parts.items()]
            for n,mat,m in group:
                body = m.translate((-126,0,0))
                pair.append((n,mat,body.mirror((1,0,0)) if hand=="right" else body))
            backdrop = ("backdrop","desk",geom.box(-410,-400,-2000,2000,0,2000))
            profiles.append((label+("　左" if hand=="left" else "　右"),shoot(group+[backdrop],
                             (900,0,50),(0,0,50),(900,745),spp,ortho_width=144)))
        seats.append((label,shoot(pair,(0,-345,382),(0,4,34),(1540,780),spp,ortho_width=296)))
    save(sheet(seats,1),"seat_compare.jpg")
    save(sheet(profiles,2),"side_compare.jpg")
