"""Reopen the delivered sliced 3MF independently of our JSON profiles."""

import zipfile
from hashlib import sha256
from xml.etree import ElementTree as ET

import numpy as np

from build_3mf import slice_project

from .audit import solid, write
from .produce import GCODE, OUT
from .roads import chains, roads

if __name__ == "__main__":
    records = {}
    for n in ["coupon", "roundtrip"]:
        source = GCODE / (n + ".3mf")
        archive = slice_project(source, OUT / "recheck" / n)
        with zipfile.ZipFile(source) as z:
            original, _ = roads._segments(z, None)

            def origin(z):
                node = ET.fromstring(z.read("3D/3dmodel.model")).find(".//{*}component")
                return np.fromstring(node.attrib["transform"], sep=" ")[9:11]

            offset = origin(z)
        with zipfile.ZipFile(archive) as z:
            paths, support = roads._segments(z, None)
            offset -= origin(z)
            paths = {
                h: [(a + offset, b + offset, w, k) for a, b, w, k in vals]
                for h, vals in paths.items()
            }
            xml = ET.fromstring(z.read("Metadata/slice_info.config"))
            info = {q.get("key"): q.get("value") for q in xml.iter() if q.get("key")}

        def signature(path):
            return sha256(
                repr(
                    [
                        (z, [(a.tolist(), b.tolist(), float(w), k) for a, b, w, k in v])
                        for z, v in path.items()
                    ]
                ).encode()
            ).hexdigest()

        records[n] = {
            "translation": offset.tolist(),
            "support": support,
            "seconds": int(info["prediction"]),
            "grams": float(info["weight"]),
            "layers": len(paths),
            "sha256": sha256(source.read_bytes()).hexdigest(),
            "original": signature(original),
            "reopened": signature(paths),
            "chains": chains(paths),
            "audit": roads.unsupported_walls(paths, shape=solid(n)),
        }
        write("replay", records)
