"""One A4 sheet per material and half. Model coordinates are always unmirrored."""

from pathlib import Path
from xml.etree import ElementTree as ET

import shapely as sh
from manifold3d import CrossSection, FillRule

from . import analysis, assembly, geom, plate, shell
from .params import DEFAULT

FOLDER = Path(__file__).resolve().parents[1] / "foam"
KINDS = ("plate", "floor")
# Straight cuts in the unmirrored case frame. Both halves follow the rear
# wall, then diverge around the controls and the different weight bays.
REAR = ((85.5, 22.3), (85.5, 31.), (89.8, 30.6), (95.8, 35.3),
        (98.7, 32.1), (100.5, 26.), (100.5, -9.7), (99.5, -13.2))
FLOOR = {
    "left": (
        (*REAR, (98.3, -14.9), (85.8, -6.1), (90.5, .8), (90.9, 4.),
         (87.3, 8.8), (89.9, 13.1), (90., 16.7), (88.5, 20.2)),
        ((74.6, -24.), (75., -16.8), (81.6, -14.5), (92.9, -22.6),
         (86.3, -32.), (80.3, -27.9)),
    ),
    "right": (
        (*REAR, (82.8, -37.), (58.2, -40.8), (52.7, -40.2), (58.7, -32.2),
         (61.3, -34.), (70.5, -20.9), (66.5, -18.1), (66.5, 3.6), (69.4, 8.1),
         (78.1, 2.), (73.1, -8.5), (77.1, -11.4), (86.1, 1.4), (84.3, 4.4),
         (89.9, 13.), (90., 16.7), (88.5, 20.2)),
    ),
}
GAP = .80
LINER = 3.
TAPE = .10
PAGE = dict(width="210mm", height="297mm", viewBox="0 0 210 297")


def frame(side, kind):
    sign = 1 if side == "left" else -1
    return sign, 105 - sign * (32 if kind == "plate" else 52), 129


def sheet(side, kind):
    """Red contours alone cut the sheet. Keep the locator drawing on its own layer."""
    p = DEFAULT
    deck = kind == "plate"
    sign, ox, oy = frame(side, kind)
    root = ET.Element("svg", xmlns="http://www.w3.org/2000/svg", **PAGE)
    ref = ET.SubElement(root, "g", id="reference", fill="#193148",
                        **{"font-family": "sans-serif", "font-size": "3.5"})

    def label(x, y, text, size=3.5):
        ET.SubElement(ref, "text", x=str(x), y=str(y), **{"font-size": str(size)}).text = text

    def points(coords):
        return " ".join(f"{ox + sign*x:.4f},{oy-y:.4f}" for x, y in coords)

    label(27, 32, "OMNIS  /  REV.0")
    label(149, 32, "A4  /  1:1  /  mm")
    label(27, 49, f"{side.upper()}    /    " + ("PLATE" if deck else "TENT FLOOR"), 8)
    label(27, 60, "Recommended: SR-S-24P 0.9 (11.1% compression) or SS-24P 1.0 (20%)" if deck else
          "LE-20    2.0     ·     L-24    3.0")
    label(27, 69, "Top view, rear at top of page. Cut red outlines only.")
    guide = ET.SubElement(ref, "g", fill="none", stroke="#a5b3bf", **{"stroke-width": "0.18"})
    if deck:
        label(27, 77, "SR-S-24P 0.8 fills the gap only (0%). Thinner pads may not touch the PCB.")
        for key in assembly.layout(p, side).keys:
            poly, = key.square(p.hole).to_polygons()
            ET.SubElement(guide, "polygon", points=points(poly))
        sites = p.plate_screws + p.plate_locators
    else:
        sites = p.base_screws
        for col in analysis.weight_stack(p, side):
            x0, x1, y0, y1 = col.bay
            ET.SubElement(guide, "polygon", points=points(sh.box(x0, y0, x1, y1).exterior.coords[:-1]))
        label(27, 184, "Grey rectangles show weight bays. Circles show case screws.")
    for x, y in sites:
        ET.SubElement(guide, "circle", cx=f"{ox+sign*x:g}", cy=f"{oy-y:g}", r="1.5")
    if deck:
        contours = [geom.rect_corners(*pad, 0) for pad in plate.PADS]
        label(27, 189, "Turn the plate over with the rear still at the top. Left and right swap.")
        label(27, 198, "   /   ".join(f"{w:.1f} × {d:.1f} mm" for _, _, w, d in plate.PADS))
        label(27, 207, "Centre each piece in its recess. No tape needed on the plate.")
    else:
        contours = FLOOR[side]
        label(27, 193, "Fasten to the floor with thin removable double-sided tape.")
        label(27, 202, "With the battery out, invert the base. Check for movement or peeling.")
        label(27, 211, "Omit any liner you cannot secure.")
    label(27, 226, "Print at 100%. Measure between the end marks before cutting.")
    ET.SubElement(ref, "path", d="M55 243H155 M55 240V246 M155 240V246", stroke="#193148",
                  fill="none", **{"stroke-width": "0.25"})
    label(97, 252, "100.0 mm")
    cut = ET.SubElement(root, "g", id="cut", fill="none", stroke="#ff0000", **{"stroke-width": "0.1"})
    for contour in contours:
        ET.SubElement(cut, "polygon", points=points(contour))
    ET.indent(root)
    return ET.tostring(root, encoding="utf-8", xml_declaration=True) + b"\n"


def read(side, kind, folder=FOLDER):
    root = ET.parse(folder / f"{side}_{kind}.svg").getroot()
    cut, = root.findall("{*}g[@id='cut']")
    if root.attrib != PAGE or "transform" in cut.attrib:
        raise ValueError("Unexpected A4 scale or transform")
    sign, ox, oy = frame(side, kind)
    pieces = []
    for elem in cut:
        if not elem.tag.endswith("}polygon") or set(elem.attrib) != {"points"}:
            raise ValueError("Expected untransformed polygons")
        coords = (map(float, pair.split(",")) for pair in elem.get("points").split())
        pieces.append(sh.Polygon([(sign * (x-ox), oy-y) for x, y in coords]))
    region = sh.MultiPolygon(pieces)
    expected = plate.PADS if kind == "plate" else FLOOR[side]
    if len(pieces) != len(expected) or not region.is_valid or region.area <= 0:
        raise ValueError("Invalid cut contours")
    return region


def footprint(region):
    return CrossSection([list(part.exterior.coords)[:-1] for part in sh.get_parts(region)], FillRule.EvenOdd)


def installed(p, lay, kind, region):
    outline = footprint(region)
    if kind == "plate":
        return shell.to_world(p, lay, geom.prism(outline, -p.seat_t, GAP-p.seat_t))
    return geom.prism(outline, p.foot_h, p.foot_h + LINER)
