"""Column spacing and minimum printable webs on the two handed plates."""

import numpy as np
import pytest

import check
from omnis_case import assembly, fixtures, plate
from omnis_case.params import DEFAULT as P


@pytest.mark.parametrize("side", assembly.SIDES)
def test_key_centres_on_deck(side):
    lay = assembly.layout(P, side)
    # Measured from the front middle key, before mirroring the right plate.
    columns = (
        (0.00, (-12.40, 4.40, 21.20)),
        (17.00, (-8.00, 9.00, 26.00)),
        (34.00, (0.00, 17.00, 34.00)),
        (51.00, (-2.95, 13.90, 30.75)),
        (67.85, (-3.60, 13.25, 30.10)),
    )
    for col, (u, values) in enumerate(columns):
        for row, v in enumerate(values):
            key = lay.key(f"c{col}r{row}")
            assert (key.u, key.v, key.rot) == pytest.approx((u, v, 0))
    assert fixtures.key_turn(P, lay.key("c0r2"), side == "left") == 180
    assert [(k.u, k.v, k.rot) for k in lay.thumbs] == [
        (*P.enter_at, P.enter_rot), (*P.thumb2_at, P.thumb2_rot), (*P.thumb3_at, P.thumb3_rot)
    ]


def inspect(p):
    lay = assembly.layout(p, "left")
    centres = {k.name: np.array([k.u, k.v]) for k in lay.alphas}
    report = check.Report()
    check.check_columns(report, p, lay, plate.printable(p, lay), centres)
    return report.failures


def test_column_clearances():
    assert not inspect(P)


def test_tight_pinky_pitch_loses_cap_clearance():
    errors = inspect(P.with_(row_pitch=(16.70, *P.row_pitch[1:])))
    assert any("文字キーのすき間 0.200" in err for err in errors)


def test_unshifted_inner_column_loses_two_perimeters():
    errors = inspect(P.with_(column_offset=(0.,) * 5))
    assert any("c4r1 爪の脇の枠" in err for err in errors)
