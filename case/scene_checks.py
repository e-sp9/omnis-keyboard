"""Single-part scenes use physical slot names, independent of material and placement."""

import math

from omnis_case import assembly, battery, fasteners, fixtures


def check_items(items, references):
    """Validate render.shoot triples before grouping by material or converting to a dict."""
    seen = set()
    for name, _, mesh in items:
        if name in seen:
            raise ValueError(f"Duplicate part: {name}")
        seen.add(name)
        if name not in references:
            raise ValueError(f"Unknown part: {name}")
        bare = references[name]
        # Boolean unions may join touching pieces. Compare topology and volume even
        # when the result remains connected. Allow float32 rounding in STL export.
        if (mesh.num_vert() != bare.num_vert() or mesh.num_tri() != bare.num_tri()
                or len(mesh.decompose()) != len(bare.decompose())
                or not math.isclose(mesh.volume(), bare.volume(), rel_tol=1e-6)):
            raise ValueError(f"Expected a single bare part: {name}")


def keeper_set(part, cup):
    """Use three distinct rigid placements of one bare mesh."""
    from omnis_case import bezel, geom, keeper
    bare = part.translate((0, 0, keeper.F))
    pieces = [(f"keeper_{j}", "pla", bezel.world(keeper.installed(bare, j))) for j in range(3)]
    check_items(pieces, {f"keeper_{j}": bare for j in range(3)})
    combined = geom.union_all(piece for _, _, piece in pieces)
    if len(combined.decompose()) != 3 or abs((combined ^ cup).volume()) >= .0005:
        raise ValueError("Overlapping keeper scene")
    return combined


def loose_parts(p, side):
    """Individual parts in the common assembly frame, before reflecting the right half."""
    parts = {"base": assembly.base_world(p, side), "foot": assembly.foot_world(p, side),
             "battery": battery.gauge(fixtures.aa_print(p)), "battery_cap": battery.lid(side),
             "battery_roof": battery.roof(), "battery_leaf": battery.leaf()}
    parts.update({f"contact_{key}": mesh for key, mesh in battery.contacts().items()})
    screws = battery.screws().decompose()
    if len(screws) != len(battery.BOLTS):
        raise ValueError("Battery screws must be separate")
    parts.update({f"battery_screw_{i}": mesh for i, mesh in enumerate(screws)})
    for i, joint in enumerate(fasteners.joints(p, assembly.layout(p, side))):
        parts[f"screw_{i}"] = joint.screw()
        parts[f"insert_{i}"] = joint.brass(p)
    return parts
