from omnis_a import geom as g


def saddle_support(carrier, side, ear=1.59, tunnel=2.38, bevel=True):
    """Subtraction only at saddle. Print coordinates. Slot in first bearing over ear, shorter tunnel."""

    def remove(m, tool):
        return m - (tool.mirror((1, 0, 0)) if side == "right" else tool)

    m = carrier
    for y in [-22.35, 19.65]:
        m = remove(m, g.box(33.8 + ear, 36.0, y - 2.65, y + 2.65, 14.995, 16.1))
    m = remove(m, g.box(14.0, 18.8, -36.11, -32.90 - tunnel, 14.995, 16.1))
    if bevel:
        for y in [-15.35, 12.65]:
            for d in (-1, 1):
                u = y + 2.855 * d
                m = remove(
                    m, g.loft(g.rect(35.39, u, 1.58, 2.25), 1.19, g.rect(34.61, u, 0.02, 2.25), 2.77)
                )
    return g.weld(m)
