"""Render the unsliced projects from above, with the published per-plate estimates."""

import json
import zipfile
from xml.etree import ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .params import MODEL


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
    color = np.array(hue)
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


def wall_label(archive, settings):
    config = ET.fromstring(archive.read("Metadata/model_settings.config"))
    by_generator = {}
    for obj in config.findall("object"):
        def setting(key):
            override = obj.find(f"metadata[@key='{key}']")
            return override.get("value") if override is not None else settings[key]

        name = setting("wall_generator").title()
        by_generator.setdefault(name, set()).add(int(setting("wall_loops")))
    if len(by_generator) == 1:
        (name, loops), = by_generator.items()
        counts = " + ".join(map(str, sorted(loops)))
        return f"{counts} walls    /    {name}"
    return " + ".join("/".join(map(str, sorted(loops))) + " " + name
                      for name, loops in sorted(by_generator.items()))


def render(folder, plates, readme, output):
    # Reuse the table so a fresh slice's timing jitter cannot change the image.
    rows = readme.read_text().splitlines() if readme else []
    image = Image.new("RGB", (1320, 96 + 384 * ((len(plates) + 3) // 4)), "#edf1f5")
    draw = ImageDraw.Draw(image)

    def caption(x, y, text, size=20, color="#193344"):
        draw.text((x, y), text, font=ImageFont.load_default(size), fill=color, anchor="mm")

    caption(237, 39, f"OMNIS   /   {MODEL}", 27)
    caption(669, 39, "A1 mini   /   180 x 180 mm   /   PLA Basic   /   variable layers", 18)
    if readme:
        total, = [line for line in rows if line.startswith("| **合計** | **12枚**")]
        duration, weight = (cell.strip(" *") for cell in total.split("|")[-3:-1])
        caption(1137, 39, f"Total    {duration}    {weight} g", 20)
    for i, name in enumerate(sorted(plates)):
        x, y = 30 + 320 * (i % 4), 94 + 384 * (i // 4)
        code, label = name.split("_", 1)
        path = folder / f"{name}.3mf"
        estimate = ""
        if readme:
            row, = [line for line in rows if line.startswith(f"| [{path.name}]")]
            duration, weight = (cell.strip() for cell in row.split("|")[-3:-1])
            estimate = f"      {duration}      {weight} g"
        with zipfile.ZipFile(path) as archive:
            settings = json.loads(archive.read("Metadata/project_settings.config"))
            walls = wall_label(archive, settings)
            tile, count = bed(archive, list(bytes.fromhex(settings["filament_colour"][0][1:])))
        draw.rounded_rectangle((x-8, y-19, x+308, y+350), 12, fill="#ffffff")
        image.paste(tile, (x+15, y+24))
        draw.rectangle((x+15, y+24, x+285, y+294), outline="#becbd4")
        caption(x+150, y+3, code + "    " + label.replace("_", " ").title(), 18)
        label = "Local support" if settings["enable_support"] == "1" else "No support"
        caption(x+150, y+313, f"{label}    /    {walls}", 16, "#255469")
        caption(x+150, y+334, f"{count} {'pc' if count == 1 else 'pcs'}{estimate}", 16)

    image.save(output, optimize=True)
