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
            items += [("box", "band" if section is not None else "foot", door.holder(p)), ("strap", "pad" if section is not None else "wheel", door.strap_world(p,lift=p.door_ribbon))]
            items += [("ribbon", "case" if section is not None else "band", door.ribbon(p,raised=remove))]
            if not empty:
                cell = door.cell(p,14.5,50.5,p.door_ribbon)
                items.append(("aa","case",cell))
            if not remove:
                items += [("door", "voice" if section is not None else "panel", door.moving(p, lid, angle, drop))]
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
    steps = [("閉じた状態", {}), ("外側の長辺を押す　5°", dict(angle=5)),
             ("山を越えた位置　10°", dict(angle=10)),
             ("内側の長辺が上がる　14°", dict(angle=14)),
             ("短辺の耳が出口へ回る　24°", dict(angle=24)),
             ("長辺をつまむ　28°", dict(angle=p.door_tilt)),
             ("上へ抜く", dict(angle=p.door_tilt,drop=11)),
             ("帯の端を起こした状態", dict(remove=True))]
    frames = [(label, photo(scene("left", **state), (22, 1, 65), (108, -65, 90), 76, (790, 615)))
              for label, state in steps]
    save(sheet(frames, 2), "opening.jpg")
    cut = []
    for y, part in ((f.cy-16,"引き止めと奥の壁"),(f.cy,"板ばね"),(f.cy+28.15,"軸受け"),(f.cy+26.56,"斜辺裏の円弧"),(f.cy+14.9,"単三と帯")):
        for deg in (0,14,p.door_tilt):
            cut.append((f"{part}　{deg:g}°", photo(scene("left",section=y,angle=deg),
                        (20,0,59.2),(0,-200,1),47,(804,560))))
    save(sheet(cut, 3), "section.jpg")
    # 部品を同じ縮尺で、外した状態のまま並べる。
    all_parts=scene("left",remove=True)
    pieces=[]
    for key,label in (("door","蓋"),("strap","押さえ板"),("ribbon","取り出し帯"),
                      ("box","電池箱"),("aa","単三")):
        raw=lid if key=="door" else next(v for n,_,v in all_parts if n=="left"+key)
        mat=dict(door="panel",aa="case",strap="wheel",ribbon="band",box="foot").get(key,"rubber")
        lo,hi=np.array(raw.bounding_box()).reshape((2,3))
        pieces.append((label,[(key,mat,raw.translate(-(lo+hi)/2+[0,0,22]))]))
    items=[]
    for (label,ps),x in zip(pieces,[-54.,-25.,-3.,24.,49.]):
        items += [(n,mat,m.translate((x,0,0))) for n,mat,m in ps]
    save(photo(items,(0,0,22),(22,-110,310),154,(1800,1130)),"exploded.jpg")
    cp=load_manifold(stl/"door_fit_test.stl")[1].rotate((180,0,0)).translate((0,0,24))
    save(photo([("sample","panel",cp),("test","panel",lid.translate((42,0,13)))],
               (42,0,14),(22,-105,260),113,(1350,1080)),"coupon.jpg")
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
