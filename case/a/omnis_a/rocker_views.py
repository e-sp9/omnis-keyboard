"""Direct Mitsuba views of the mounted rocker, with the main set as control."""

from manifold3d import Manifold
from PIL import Image

from . import assembly, shell
from . import fasteners as f
from . import geom as g
from . import rocker as r
from .params import DEFAULT as p


def render(engine, folder, output, spp):
    output.mkdir(parents=True, exist_ok=True)
    kit = r.parts_in_place(folder)
    shoot = engine.shoot

    def save(pic, name):
        pic.save(output / (name + ".jpg"), quality=94)
        print(name, flush=True)

    def items(side, old=False, angle=0, lift=0, press=None):
        travel = (
            r.KEY if (press if press is not None else (0 < angle < 12)) else (r.SEAT if angle == 0 else 0.0)
        )
        pose = list(r.extraction())[lift]
        lay = assembly.layout(p, side)
        foot = assembly.foot_world(p, side) if old else kit["turn_" + side + "_foot"]
        if side == "right" and not old:
            foot = foot.mirror((1, 0, 0))
        dome = Manifold.sphere(1, 80).trim_by_plane((0, 0, -1), 0).scale((p.pad_d / 2, p.pad_d / 2, p.pad_h))
        pads = g.union_all(dome.translate((*c, p.pad_pocket_depth)) for c in shell.pad_centres(p, lay))
        socket = Manifold.cylinder(1.2, 0.866, 0.866, 6)
        screws = g.union_all(
            j.screw() - j.world(socket.translate((0, 0, j.grip + 1)))
            for j in f.joints(p, lay)
            if j.group == "底面"
        )
        yield "foot", "caps", foot
        yield "screws", "case", screws if old else screws.translate(r.UP)
        yield "feet", "wheel", pads
        if not old:
            yield "guide", "caps", r.guide()
            yield "film", "wheel", r.draw_cell(r.ribbon(), pose)
            lid = kit["turn_lid"] if side == "left" else kit["turn_right_lid"].mirror((1, 0, 0))
            yield "door", "caps", r.spin(lid, angle)
            yield "rod", "foot", r.pin()
            yield "pins", "foot", r.cross_pin()
            yield "release", "caps", r.lock(travel)
            yield "coil", "case", r.spring(travel)
            yield "cords", "wheel", r.cords()
            yield "bond", "foot", r.bedding()
            yield "holder", "foot", r.holder()
            yield "cell", "case", r.draw_cell(r.cell(), pose)
            band = r.cylinder(r.X, r.Y + 18, r.TOP - 8.05, 10, 7.28)
            yield "jacket", "voice", r.draw_cell(band, pose)
            yield "leads", "voice", g.union_all(r.lead(lay, n)[0] for n in [True, False])

    def invert(side, entries, offset, cut=False):
        for label, mat, obj in entries:
            if cut:
                mat = {"door": "voice", "rod": "case", "holder": "wheel", "film": "pad"}.get(label, mat)
                obj = obj ^ g.box(0, 43, -3, 7, -40, 23.5)
                if obj.is_empty():
                    continue
            if side == "right":
                obj = obj.mirror((1, 0, 0))
            yield side + label, mat, obj.rotate((180, 0, 0)).translate(offset)

    def pair(old):
        scene = []
        for side, dx in [("left", -113), ("right", 113)]:
            group = list(items(side, old)) + [
                ("case", "case", assembly.base_world(p, side).translate((0, 0, 0 if old else r.D)))
            ]
            scene.extend(invert(side, group, (dx, 0, 90)))
        return shoot(
            scene,
            (0, -50, 520),
            (0, 5, 90),
            (1480, 695),
            spp,
            ortho_width=236,
            desk="bed",
            exposure=1.35,
            grazing=True,
        )

    save(engine.stack(pair(True), pair(False)), "bottom")
    contact = Image.new("RGB", (1506, 2018), "white")
    for i, (angle, lift) in enumerate(
        [(0, 0), (4, 0), (34, 0), (98, 0), (98, 25), (98, 50), (98, 93), (98, 150)]
    ):
        stage = list(invert("left", items("left", angle=angle, lift=lift), (-22, 0, 60)))
        pic = shoot(
            stage,
            (-209, -148, 474),
            (0, -2, 65),
            (750, 500),
            spp,
            ortho_width=111,
            desk="bed",
            grazing=True,
            exposure=1.4,
        )
        contact.paste(pic, ((i % 2) * 756, (i // 2) * 506))
    save(contact, "motion")
    for name, cam, aim, w, size, angle in [
        ("detail", (-176, -200, 287), (0, -1, 61), 72, (1040, 900), 0),
        ("section", (0, -300, 62), (0, 0, 50), 54, (1100, 590), 0),
        ("open_section", (0, -300, 69), (0, 0, 68), 66, (1000, 964), 98),
    ]:
        stage = list(invert("left", items("left", angle=angle), (-20, 0, 60), "section" in name))
        if "section" in name:
            stage.append(("screen", "bed", g.box(-100, 100, 20, 22, 0, 200)))
        save(
            shoot(
                stage, cam, aim, size, spp, ortho_width=w, desk="bed", grazing=name == "detail", exposure=1.4
            ),
            name,
        )

    cross = []
    for a, pressed in [(0, False), (0, True), (6, True)]:
        detail = []
        for k, mat, m in items("left", angle=a, press=pressed):
            part = m ^ g.box(-2, 18, -12, -10, -9, 13)
            if k == "door":
                mat = "case"
            if not part.is_empty():
                detail.append(
                    (
                        k,
                        "voice" if k == "release" else mat,
                        part.rotate((180, 0, 0)).translate((-9, -9, 14)),
                    )
                )
        detail.append(("screen", "bed", g.box(-100, 100, 20, 21, 0, 99)))
        cross.append(
            shoot(
                detail, (0, -200, 12), (0, 0, 11), (840, 635), spp, ortho_width=24, desk="bed", exposure=1.5
            )
        )
    save(engine.stack(cross[0], engine.stack(cross[1], cross[2])), "lock_section")
    # Lay out each real part at the same scale, showing the inner face of
    # the panel and the end cheek on the trial section.
    detail = [
        ("frame", "caps", kit["turn_fit"].translate((-108, 0, 0))),
        ("lever", "caps", kit["turn_lid"].translate((-59, 0, 0))),
        ("pivot", "case", r.pin().translate((-50, 0, 0))),
        ("release", "caps", r.lock().translate((-5, 11, -r.LOCK_LOW))),
        ("coil", "case", r.spring().translate((-8, -16, -3.2))),
        ("cross", "case", r.cross_pin().translate((5, 0, -5.45))),
        ("guide", "caps", r.guide_print(r.guide()).translate((17, 0, 0))),
        ("box", "foot", r.holder().rotate((0, 180, 0)).translate((72, 0, r.TOP))),
        ("cell", "case", r.cell().translate((39, 0, -4))),
        ("tape", "wheel", r.ribbon().translate((58, 0, -4))),
    ]
    save(
        shoot(
            detail, (70, -175, 480), (-9, 0, 4), (1380, 910), spp, ortho_width=237, desk="bed", exposure=1.38
        ),
        "exploded",
    )

    for name, cam, aim, width, size in [
        ("seat", (0, -340, 381), (0, 0, 36), 292, (1400, 790)),
        ("side", (-420, -58, 65), (-62, 0, 40), 156, (1050, 680)),
    ]:

        def scene(old, name=name, cam=cam, aim=aim, size=size, width=width):
            stage = []
            for side, dx in [("left", -124), ("right", 124)]:
                if name == "side" and side == "right":
                    continue
                half = engine.populated(p, side, look=True)
                del half["foot"], half["battery"]
                parts = [
                    (k, engine.GROUP_MATERIAL[k], m if old else m.translate(r.UP)) for k, m in half.items()
                ]
                for k, mat, m in parts + list(items(side, old)):
                    if side == "right":
                        m = m.mirror((1, 0, 0))
                    stage.append((side + k, mat, m.translate((dx, 0, p.pad_lift))))
            return shoot(stage, cam, aim, size, spp, ortho_width=width)

        before, after = scene(True), scene(False)
        # Same lens and common table height. No auto-crop or resize.
        pair_view = Image.new("RGB", (before.width * 2 + 6, before.height), "white")
        pair_view.paste(before, (0, 0))
        pair_view.paste(after, (before.width + 6, 0))
        save(pair_view, name)
