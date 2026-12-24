import pytest

from check import Report, main_pcb_clearance
from omnis_case import assembly, fixtures, shell
from omnis_case.params import DEFAULT


@pytest.mark.parametrize("side", ("left", "right"))
def test_main_pcb_requires_relief(side):
    p = DEFAULT
    lay = assembly.layout(p, side)
    board = shell.to_world(p, lay, fixtures.main_board(p, lay))
    report = Report()
    main_pcb_clearance(report, p, lay, assembly.base_world(p, side), board)
    assert not report.failures

    # Keep the same board and inspection datum, restoring only the old pad tops.
    old = assembly.base_world(p.with_(pcb_relief=0), side)
    report = Report()
    main_pcb_clearance(report, p, lay, old, board)
    assert any("1.76 mm" in failure and "干渉 0.000" not in failure for failure in report.failures)
