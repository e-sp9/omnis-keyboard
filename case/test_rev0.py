"""Exercise the byte lock on disposable copies only."""

import os
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

import rev0
from omnis_case import workdir


class PublishedRelease(unittest.TestCase):
    def test_published_set(self):
        rev0.verify()


class ReleaseLock(unittest.TestCase):
    def setUp(self):
        workdir.scratch().mkdir(parents=True, exist_ok=True)
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory(dir=workdir.scratch())))
        self.enterContext(patch.dict(os.environ, OMNIS_ALLOW_REV0_CHANGE="", OMNIS_UNLOCK_FROZEN_CORE=""))
        for folder in ("stl", "3mf", "foam"):
            shutil.copytree(rev0.HERE / folder, self.root / folder)

    def change(self, name):
        with (self.root / name).open("r+b") as stream:
            byte = stream.read(1)
            stream.seek(0)
            stream.write(bytes([byte[0] ^ 1]))

    def rejected(self, name):
        with self.assertRaisesRegex(ValueError, name):
            rev0.verify(self.root)

    def test_single_byte(self):
        for name in ("stl/left_corner_module.stl", "stl/build.json", "3mf/04b_left_corner_bezel.3mf",
                     "foam/left_floor.svg"):
            with self.subTest(name=name):
                self.change(name)
                self.rejected(name)
                self.change(name)

    def test_membership(self):
        for name in ("stl/new.stl", "3mf/new.3mf", "foam/.hidden"):
            (self.root / name).touch()
            self.rejected(name)
            (self.root / name).unlink()
        (self.root / "stl/keycap_tray.stl").unlink()
        self.rejected("keycap_tray.stl")

    def test_limited_change(self):
        os.environ["OMNIS_ALLOW_REV0_CHANGE"] = "left_corner_module.stl,04a_left_corner_module.3mf"
        self.change("stl/left_corner_module.stl")
        self.change("3mf/04a_left_corner_module.3mf")
        rev0.verify(self.root)
        self.change("stl/build.json")
        self.rejected("build.json")

    def test_core_requires_both_permissions(self):
        for name in ("3mf/01a_left_case.3mf", "stl/right_battery_leaf.stl",
                     "stl/right_ball_cup.stl", "foam/right_plate.svg"):
            with self.subTest(name=name):
                self.change(name)
                with patch.dict(os.environ, OMNIS_UNLOCK_FROZEN_CORE="1"):
                    self.rejected(name)
                with patch.dict(os.environ, OMNIS_ALLOW_REV0_CHANGE=Path(name).name):
                    self.rejected(name)
                    with patch.dict(os.environ, OMNIS_UNLOCK_FROZEN_CORE="1"):
                        rev0.verify(self.root)
                self.change(name)
