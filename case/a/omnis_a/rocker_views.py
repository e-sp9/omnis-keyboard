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

    def items(side, old=False, angle=0, lift=0):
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
        yield "screws", "case", screws
        yield "feet", "pad", pads
        if not old:
            yield "guard", "foot", r.guard()
            yield "film", "wheel", r.ribbon().translate((0, 0, -lift))
            lid = kit["turn_lid"] if side == "left" else kit["turn_right_lid"].mirror((1, 0, 0))
            yield "door", "caps", r.spin(lid, angle)
            yield "rod", "case", r.pin()
            yield "seal", "foot", r.pin_seal()
            yield "brake", "wheel", r.brake()
            yield "holder", "foot", r.holder()
            yield "cell", "case", r.cell().translate((0, 0, -lift))
            band = r.cylinder(r.X, r.Y + 18, r.TOP - 8.05, 10, 7.28)
            yield "jacket", "voice", band.translate((0, 0, -lift))
            yield "leads", "voice", g.union_all(r.lead(lay, n)[0] for n in [True, False])

    def invert(side, entries, offset, cut=False):
        for label, mat, obj in entries:
            if cut:
                obj = obj ^ g.box(0, 43, -3, 7, -40, 18)
                if obj.is_empty():
                    continue
            if side == "right":
                obj = obj.mirror((1, 0, 0))
            yield side + label, mat, obj.rotate((180, 0, 0)).translate(offset)

    def pair(old):
        scene = []
        for side, dx in [("left", -113), ("right", 113)]:
            group = list(items(side, old)) + [("case", "case", assembly.base_world(p, side))]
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
    contact = Image.new("RGB", (1506, 1512), "white")
    for i, (angle, lift) in enumerate([(0, 0), (14, 0), (50, 0), (90, 0), (90, 8), (90, 21)]):
        stage = list(invert("left", items("left", angle=angle, lift=lift), (-22, 0, 60)))
        pic = shoot(
            stage,
            (192, -145, 490),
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
        ("detail", (-126, -260, 298), (0, -1, 61), 72, (1040, 900), 0),
        ("section", (0, -300, 70), (0, 0, 52), 51, (1100, 590), 0),
        ("open_section", (0, -300, 91), (0, 0, 63), 51, (1000, 850), 90),
    ]:
        stage = list(invert("left", items("left", angle=angle), (-21, 0, 60), "section" in name))
        save(shoot(stage, cam, aim, size, spp, ortho_width=w, desk="bed", grazing=True, exposure=1.4), name)

    # Lay out each real part at the same scale, showing the inner face of
    # the panel and the end cheek on the trial section.
    detail = [
        ("frame", "caps", kit["turn_fit"].translate((-92, 0, 0))),
        ("lever", "caps", kit["turn_lid"].translate((-76, 0, 0))),
        ("pivot", "case", r.pin().translate((-48, 0, 0))),
        ("pad", "wheel", r.brake().translate((-35, 0, 0))),
        ("guard", "caps", r.guard().rotate((0, 180, 0)).translate((-5, 0, 12))),
        ("box", "foot", r.holder().rotate((0, 180, 0)).translate((35, 0, r.TOP))),
        ("cell", "case", r.cell().translate((12, 0, 0))),
        ("tape", "wheel", r.ribbon().translate((36, 0, 0))),
    ]
    save(
        shoot(
            detail, (70, -175, 480), (-9, 0, 4), (1380, 910), spp, ortho_width=199, desk="bed", exposure=1.38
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
                parts = [(k, engine.GROUP_MATERIAL[k], m) for k, m in half.items()]
                for k, mat, m in parts + list(items(side, old)):
                    if side == "right":
                        m = m.mirror((1, 0, 0))
                    stage.append((side + k, mat, m.translate((dx, 0, p.pad_lift))))
            return shoot(stage, cam, aim, size, spp, ortho_width=width)

        save(engine.stack(scene(True), scene(False)), name)
