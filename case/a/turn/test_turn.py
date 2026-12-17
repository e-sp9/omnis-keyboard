"""Run explicitly with python -m unittest turn.test_turn."""

import unittest

import numpy as np

from .cell import antenna, bulk, cell, holder, pull, shells, tape
from .check import motion, overlap, ties
from .estimate import bridges
from .geometry import B, cam, host, spin, t
from .load import influence
from .opening import envelopes, jaw
from .probe import scan


class Trial(unittest.TestCase):
    def test_clear_with_retention(self):
        for side in ("left", "right"):
            q = motion(side)
            self.assertLess(
                max(
                    [q["static"], q["removal"][0]]
                    + [x[0] for x in q["rotation"].values()]
                ),
                1e-5,
            )
            self.assertGreater(
                min(*q["stops"], q["early"], q["forgotten"], q["half"]), 0.1
            )

    def test_holder_change(self):
        for side in ("left", "right"):
            m = host(side)
            self.assertLess(overlap(m, holder()), 1e-5)
            self.assertLess(overlap(m, ties()), 1e-5)
            self.assertGreater(overlap(m, shells()), 4)
            self.assertLess(overlap(host(side, 8.6), shells()), 1e-5)
            box = bulk().minkowski_sum(B(-0.15, 0.15, -0.15, 0.15, -0.1, 0.1))
            self.assertGreaterEqual(antenna(side).min_gap(box, 20), 6.524)
            self.assertLess(
                antenna(side).min_gap(box.translate((0, 0, 0.25)), 20), 6.524
            )

    def test_tilt(self):
        m = pull(cell() + tape(), angle=6)
        self.assertGreater(overlap(m, holder(length=56, end=2.2)), 5)
        for a in range(19):
            w = pull(cell() + tape(), angle=a)
            self.assertLess(overlap(w, holder()), 1e-5)
            self.assertLess(overlap(w, spin(cam(), t.sweep)), 1e-5)

    def test_opening(self):
        for side in ("left", "right"):
            for _, room, hits, _ in jaw(side):
                self.assertGreaterEqual(room, 2.35)
                self.assertFalse(hits)
            self.assertTrue(any(row[2] for row in jaw(side, True)))
            for piece in envelopes():
                swept = (piece + piece.translate((0, 0, -22))).hull()
                self.assertLess(overlap(host(side), swept), 1e-5)
                self.assertLess(overlap(spin(cam(), 72), swept), 1e-5)

    def test_plate(self):
        load = np.array(list(influence()))
        self.assertGreater(load[:, -1].min(), 0.1)
        self.assertLess(load[:, 3].min(), -1.0)
        self.assertGreater(load[:, 6].max(), 1.0)

    def test_probe(self):
        self.assertEqual(scan("left")[1], 0)
        self.assertGreater(scan("left", 0.2, (0.35, 0.40))[1], 0)

    def test_bridge_end(self):
        def road(x, y, kind):
            return np.array(x), np.array(y), 0.42, kind

        paths = {
            0.2: [road((x, -1), (x, 1), "Outer wall") for x in (0, 5)],
            0.4: [road((0, 0), (5, 0), "Bridge")],
        }
        self.assertEqual(bridges(paths), (2, []))
        paths[0.2].pop()
        self.assertEqual(bridges(paths), (2, [(0.4, 5.0, 0.0)]))
