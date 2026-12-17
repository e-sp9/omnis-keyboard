"""Compare the archived B8 slice with the identical path grouping as the B9 slice."""

import json
import sys
import zipfile
from pathlib import Path

import numpy as np

from .produce import OUT
from .roads import chains, roads

if __name__ == "__main__":
    directory = Path(sys.argv[1])
    controls = {}
    for n in ["cap", "coupon", "left_frame", "right_frame", "retainer", "left_carrier", "right_carrier"]:
        with zipfile.ZipFile(directory / (n + ".3mf")) as z:
            paths, _ = roads._segments(z, None)
        result = chains(paths)
        print(n, np.sum(list(result.values()), axis=0), flush=True)
        controls[n] = result
    (OUT / "chains_b8.json").write_text(json.dumps(controls, indent=2))
