"""One A4 sheet per material and half. Model coordinates are always unmirrored."""

from pathlib import Path
from xml.etree import ElementTree as ET

import shapely as sh
from manifold3d import CrossSection, FillRule

from . import analysis, assembly, geom, plate, shell
from .params import DEFAULT

FOLDER = Path(__file__).resolve().parents[1] / "foam"
KINDS = ("plate", "floor")
# Centre on the flat strip between the inside wall and the corner hardware.
FLOOR = ((94.7, 9., 8., 30.),)
GAP = .80
LINER = 3.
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
    label(27, 60, "SR-S-24P    0.8 / 0.9     ·     SS-24P    1.0" if deck else "LE-20    2.0     ·     L-24    3.0")
    label(27, 69, "Top view, rear at top of page. Cut red outlines only.")
    guide = ET.SubElement(ref, "g", fill="none", stroke="#a5b3bf", **{"stroke-width": "0.18"})
    if deck:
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
    label(27, 198, "5 × 8.0 × 2.6 mm     +     1 × 2.2 × 5.6 mm" if deck else "1 × 8.0 × 30.0 mm")
    label(27, 207, "Centre each piece in its recess." if deck else
          "From inner rear screw to centre: 6.2 mm inward, 26 mm forward.")
    label(27, 226, "Print at 100%. Measure between the end marks before cutting.")
    ET.SubElement(ref, "path", d="M55 243H155 M55 240V246 M155 240V246", stroke="#193148",
                  fill="none", **{"stroke-width": "0.25"})
    label(97, 252, "100.0 mm")
    cut = ET.SubElement(root, "g", id="cut", fill="none", stroke="#ff0000", **{"stroke-width": "0.1"})
    for x, y, w, d in plate.PADS if deck else FLOOR:
        ET.SubElement(cut, "polygon", points=points(geom.rect_corners(x, y, w, d, 0)))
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
    expected = plate.PADS if kind == "plate" else FLOOR
    if len(pieces) != len(expected) or not region.is_valid or region.area <= 0:
        raise ValueError("Invalid cut contours")
    return region


def footprint(region):
    return CrossSection([list(part.exterior.coords)[:-1] for part in region.geoms], FillRule.EvenOdd)


def installed(p, lay, kind, region):
    outline = footprint(region)
    if kind == "plate":
        return shell.to_world(p, lay, geom.prism(outline, -p.seat_t, GAP-p.seat_t))
    return geom.prism(outline, p.foot_h, p.foot_h + LINER)
