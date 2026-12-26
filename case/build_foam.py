"""Write the four 1:1 foam templates and optional individual cutting blocks."""

import argparse
from pathlib import Path

import build
from omnis_case import assembly, foam, geom


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, help="optional directory outside the repository for 2 mm cutting blocks")
    args = parser.parse_args()
    if args.out and args.out.resolve().is_relative_to(Path(__file__).resolve().parent.parent):
        parser.error("Keep cutting blocks outside the repository")
    foam.FOLDER.mkdir(exist_ok=True)
    for side in assembly.SIDES:
        for kind in foam.KINDS:
            path = foam.FOLDER / f"{side}_{kind}.svg"
            path.write_bytes(foam.sheet(side, kind))
            for i, part in enumerate(foam.read(side, kind).geoms, 1):
                if not args.out or (kind == "plate" and side == "right"):
                    continue
                x, y, u, v = part.bounds
                name = f"{u-x:g}x{v-y:g}" if kind == "plate" else f"{side}_floor_{i}"
                outline = foam.footprint(part)
                if side == "right":
                    outline = outline.mirror((1, 0))
                build.write_stl(geom.prism(outline, 0, 2), args.out / f"guide_{name}.stl")


if __name__ == "__main__":
    main()
