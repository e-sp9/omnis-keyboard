"""Unsliced Bambu Studio projects for the A1 mini, and their slices, in an isolated data directory."""

from functools import cache

import numpy as np
import shapely as sh

from . import cap_stand as stand, keycaps

PROCESS = {
    "layer_height": "0.08",
    "initial_layer_print_height": "0.12",
    "wall_loops": "24",
    "slice_closing_radius": "0.0001",
    "enable_arc_fitting": "0",
    "resolution": "0.012",
    "wall_generator": "arachne",
    "brim_type": "no_brim",  # the pad is part of the model and keeps away from the shoulder of the key
    "top_shell_layers": "16",
    "bottom_shell_layers": "16",
    "minimum_sparse_infill_area": "1000",
    "seam_position": "back",  # the open side of the keys faces the back of the printer
    "seam_gap": "0%",
    "elefant_foot_compensation": "0",
    "enable_support": "0",
    "outer_wall_line_width": "0.5",
    "inner_wall_line_width": "0.48",
    "initial_layer_line_width": "0.48",
    "initial_layer_speed": ["25"],
    "initial_layer_infill_speed": ["25"],
    "outer_wall_speed": ["30"],
    "inner_wall_speed": ["30"],  # also for short roads that the slicer does not take for overhangs
    "enable_overhang_speed": ["1"],
    "overhang_1_4_speed": ["0"],  # below a quarter of the width: no change, so that the dish stays even
    "overhang_2_4_speed": ["25"],
    "overhang_3_4_speed": ["20"],
    "overhang_4_4_speed": ["15"],
    "overhang_totally_speed": ["15"],
    "bridge_speed": ["20"],
    "reduce_crossing_wall": "1",
    "reduce_infill_retraction_mode": "Disabled",
    "curr_bed_type": "Textured PEI Plate",
    "wall_distribution_count": "1",
    "min_feature_size": "100%",
    "min_bead_width": "85%",
    "wall_transition_angle": "35",
    "wall_transition_length": "50%",
    "wall_transition_filter_deviation": "25%",
    "top_one_wall_type": "not apply",
    "small_perimeter_speed": ["80%"],
}
FILAMENT = {
    "slow_down_layer_time": ["6"],
    "textured_plate_temp": ["65"],
    "textured_plate_temp_initial_layer": ["65"],
}
MACHINE = {
    "wipe": ["0"],
    "z_hop": ["0.6"],
    "z_hop_types": ["Normal Lift"],
    "retraction_minimum_travel": ["0"],
}


ROWS = {
    "05_black_cap_delta": [["thumb_main"] * 2, ["thumb_sub"] * 2],
    "06a_black_caps": [
        *[["c1"] * 6 for _ in range(4)],
        ["home", "c1", "c1", "c1", "c1", "home"],
        ["click", "thumb_main", "c1", "thumb_main", "thumb_sub"],
        ["thumb_sub"] * 3,
    ],
    "06b_copper_voice": [["voice"]],
    "07e_black_cap_fit": [["c1"]],
}


@cache
def footprint(name):
    """Pad and foot relative to the switch seat."""
    return sh.unary_union([stand.pad(name)[0], stand.foot(name)]).buffer(0.2, join_style="mitre").buffer(-0.2, join_style="mitre")


def shade(name):
    """Bounding box of the printed key seen from above, relative to the switch seat."""
    x0, y0, _, x1, y1, _ = stand.to_print(stand.shape(name), name).bounding_box()
    return sh.box(x0, y0, x1, y1)


@cache
def middle(name):
    """Middle of the bounding box of key and stand, relative to the switch seat."""
    box = np.reshape(stand.printable(name).bounding_box(), (2, 3))
    return box.mean(0)[:2]


def arrange(rows, gap, clear):
    """Seat positions: rows centred on the bed, moved up to the row before. Whole millimetres, so
    that the coordinates of equal keys are rounded alike in the G-code."""
    placed, shapes = [], []
    for row in rows:
        pads = [footprint(n) for n in row]
        x, xs = 0.0, []
        for p in pads:
            xs.append(x - p.bounds[0])
            x += p.bounds[2] - p.bounds[0] + gap
        xs = [round(v - (x - gap) / 2) for v in xs]
        y = 0
        line = [sh.affinity.translate(p, v, 0) for p, v in zip(pads, xs, strict=True)]
        if shapes:
            y = round(max(s.bounds[3] for s in shapes)) + 40
            while all(sh.affinity.translate(p, 0, y - 1).distance(s) >= clear for p in line for s in shapes):
                y -= 1
        placed += [(n, v, y) for n, v in zip(row, xs, strict=True)]
        shapes += [sh.affinity.translate(p, 0, y) for p in line]
    # The leaning keys reach further forward than their pads.
    leaning = [sh.affinity.translate(shade(n), x, y) for n, x, y in placed]
    box = sh.unary_union(shapes + leaning).bounds
    dx, dy = round(90 - (box[0] + box[2]) / 2), round(90 - (box[1] + box[3]) / 2)
    return [(n, x + dx, y + dy) for n, x, y in placed]


@cache
def seats(plate):
    gaps = (2.0, 1.4) if plate == "06a_black_caps" else (6, 6)
    return arrange(ROWS[plate], *gaps)


def items(plate):
    return [("cap_fit_test" if plate == "07e_black_cap_fit" else keycaps.FILES[n],
             *(np.array([x, y]) + middle(n))) for n, x, y in seats(plate)]
