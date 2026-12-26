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
    blocks = set()
    for side in assembly.SIDES:
        for kind in foam.KINDS:
            path = foam.FOLDER / f"{side}_{kind}.svg"
            path.write_bytes(foam.sheet(side, kind))
            for part in foam.read(side, kind).geoms:
                x, y, u, v = part.bounds
                blocks.add((round(u-x, 3), round(v-y, 3)))
    if args.out:
        for w, d in sorted(blocks):
            block = geom.prism(geom.rect(0, 0, w, d), 0, 2)
            build.write_stl(block, args.out / f"guide_{w:g}x{d:g}.stl")


if __name__ == "__main__":
    main()
