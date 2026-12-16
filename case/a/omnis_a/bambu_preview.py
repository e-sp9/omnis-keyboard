"""Render the unsliced projects from above, with the published per-plate estimates."""

import json
import zipfile
from xml.etree import ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .params import MODEL

PALETTE = {"silver": [155, 169, 182], "black": [48, 63, 76], "copper": [193, 108, 53]}


def top_faces(archive, component, hue):
    mesh = ET.fromstring(archive.read(component.get("{http://schemas.microsoft.com/3dmanufacturing/production/2015/06}path").lstrip("/")))
    mesh = mesh.find(f".//{{*}}object[@id='{component.get('objectid')}']")
    vertices = np.array([[float(v.get(k)) for k in "xyz"] for v in mesh.findall(".//{*}vertex")])
    indices = [[int(t.get(k)) for k in ("v1", "v2", "v3")] for t in mesh.findall(".//{*}triangle")]
    triangles = vertices[indices]
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    light = normals @ [-0.5, 0.55, 0.65] / np.maximum(1e-12, np.linalg.norm(normals, axis=1))
    height = triangles[:, :, 2].mean(axis=1)
    shade = (height - height.min()) / max(1., float(np.ptp(height)))
    color = np.array(PALETTE[hue])
    for k in height.argsort(kind="stable"):
        if normals[k, 2] > 0:
            fill = color * (.60 + .45 * light[k]) + shade[k] * 48
            yield triangles[k, :, :2], tuple(np.clip(fill, 0, 255).astype(int))


def xy(node):
    matrix = np.fromstring(node.get("transform"), sep=" ")
    if not np.array_equal(matrix[:9], np.eye(3).ravel()):
        raise ValueError("Expected translation only")
    return matrix[9:11]


def bed(archive, hue):
    # Six pixels per millimetre before downsampling. The origin is at bottom left.
    tile = Image.new("RGB", (1080, 1080), "#fcfdff")
    pen = ImageDraw.Draw(tile)
    for g in range(0, 1081, 180):
        pen.line((0, g, 1080, g), fill="#d6dfe4", width=3)
        pen.line((g, 0, g, 1080), fill="#d6dfe4", width=3)
    model = ET.fromstring(archive.read("3D/3dmodel.model"))
    shapes = {}
    for obj in model.findall("{*}resources/{*}object"):
        component = obj.find("{*}components/{*}component")
        shapes[obj.get("id")] = xy(component), list(top_faces(archive, component, hue))
    items = model.findall("{*}build/{*}item")
    for item in items:
        offset, faces = shapes[item.get("objectid")]
        center = xy(item) + offset
        for tri, color in faces:
            pixels = (tri + center) * [6, -6] + [0, 1080]
            pen.polygon(pixels.ravel().tolist(), fill=color)
    return tile.resize((270, 270), Image.Resampling.LANCZOS), len(items)


def render(folder, plates, readme, output):
    # Reuse the table so a fresh slice's timing jitter cannot change the image.
    rows = readme.read_text().splitlines()
    image = Image.new("RGB", (1320, 2400), "#edf1f5")
    draw = ImageDraw.Draw(image)

    def caption(x, y, text, size=20, color="#193344"):
        draw.text((x, y), text, font=ImageFont.load_default(size), fill=color, anchor="mm")

    caption(237, 39, f"OMNIS   /   {MODEL}", 27)
    caption(930, 39, "A1 mini    /    180 x 180 mm    /    PLA Basic    /    0.20 + 0.12 mm", 24)
    for i, name in enumerate(plates):
        x, y = 30 + 320 * (i % 4), 94 + 384 * (i // 4)
        code, hue, label = name.split("_", 2)
        path = folder / f"{name}.3mf"
        row, = [line for line in rows if line.startswith(f"| [{path.name}]")]
        duration, weight = (cell.strip() for cell in row.split("|")[-3:-1])
        with zipfile.ZipFile(path) as archive:
            settings = json.loads(archive.read("Metadata/project_settings.config"))
            tile, count = bed(archive, hue)
        draw.rounded_rectangle((x-8, y-19, x+308, y+350), 12, fill="#ffffff")
        image.paste(tile, (x+15, y+24))
        draw.rectangle((x+15, y+24, x+285, y+294), outline="#becbd4")
        caption(x+150, y+3, code + "    " + label.replace("_", " ").title())
        walls = f"{settings['wall_loops']} walls    /    {settings['wall_generator'].title()}"
        label = "Local support" if settings["enable_support"] == "1" else hue.title()
        caption(x+150, y+313, f"{label}    /    {walls}", 16, "#255469")
        caption(x+150, y+334, f"{count} {'pc' if count == 1 else 'pcs'}      {duration}      {weight} g", 16)

    caption(500, 2040, "01   /   Silver cases", 23)
    caption(500, 2100, "0.12 mm above 54 mm", 19)
    caption(500, 2140, "8 mm outer brim", 19)
    caption(500, 2180, "Rear + web + roof supports", 19)
    caption(500, 2220, "Normal Lift   /   0.6 mm", 19)
    caption(500, 2290, "Reprint 01a + 01b with", 19, "#087660")
    caption(500, 2320, "both new feet (02c + 02d)", 19, "#087660")
    caption(820, 2040, "07f + 07g   /   Trials", 23)
    caption(820, 2100, "Left roof and web", 19)
    caption(820, 2140, "4 mm outer brim", 19)
    caption(820, 2180, "Web support on 07g only", 19)
    caption(820, 2220, "Full towers on 01a + 01b only", 18)
    caption(820, 2290, "07b lacks the new light shields", 17, "#255469")
    caption(820, 2320, "and updated guide tips", 17, "#255469")
    caption(1140, 2023, "Choose one set", 24)
    caption(1140, 2074, "Reuse 35 caps + cup", 19)
    caption(1140, 2104, "01a - 05   (9 files)", 19)
    caption(1140, 2135, "Add 06c only for a new cup", 17, "#255469")
    caption(1140, 2189, "All 39 caps + new cup", 19)
    caption(1140, 2219, "01a - 04  +  06a - 06c", 19)
    caption(1140, 2282, "07  /  Test pieces", 17)
    caption(1140, 2316, "08  /  Mock parts", 17)
    image.save(output, optimize=True)
