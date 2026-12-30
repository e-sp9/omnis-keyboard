"""Regression cases use the actual composed meshes from the assembled renderer."""

import unittest
from unittest.mock import patch

import render
import scene_checks
from omnis_case import manifest
from omnis_case.params import DEFAULT


class SingleParts(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bare = scene_checks.loose_parts(DEFAULT, "left")
        cls.full = render.populated(DEFAULT, "left")

    def test_bare_scene(self):
        items = render.exploded_items(DEFAULT, "left", self.bare)
        self.assertEqual({name for name, _, _ in items}, set(self.bare))
        self.assertEqual(sum(name.startswith("contact_") for name, _, _ in items), 2)
        self.assertEqual(sum(name.startswith("battery_screw_") for name, _, _ in items), 4)

    def test_cell_with_both_contacts_and_four_screws(self):
        with self.assertRaisesRegex(ValueError, "single bare part: battery"):
            render.exploded_items(DEFAULT, "left", {"battery": self.full["battery"]})

    def test_foot_with_lid(self):
        with self.assertRaisesRegex(ValueError, "single bare part: foot"):
            render.exploded_items(DEFAULT, "left", {"foot": self.full["foot"]})

    def test_just_one_contact(self):
        for end in ("contact_plus", "contact_minus"):
            with self.subTest(end=end), self.assertRaisesRegex(ValueError, "single bare part: battery"):
                render.exploded_items(DEFAULT, "left", {"battery": self.bare["battery"] + self.bare[end]})

    def test_composite_alone(self):
        with self.assertRaisesRegex(ValueError, "single bare part: foot"):
            scene_checks.check_items([("foot", "pla", self.bare["foot"] + self.bare["battery_cap"])], self.bare)

    def test_duplicate_insert_after_translation(self):
        items = render.exploded_items(DEFAULT, "left", self.bare)
        items.append(("insert_0", "hardware", self.bare["insert_0"].translate((0, 0, 80))))
        with self.assertRaisesRegex(ValueError, "Duplicate part: insert_0"):
            scene_checks.check_items(items, self.bare)


class PartsSheet(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.stl = render.HERE / "stl"
        _, _, cls.files = manifest.load_intact_set(cls.stl, None, None)
        cls.parts = render.build.all_parts(DEFAULT)

    def test_released_parts(self):
        with patch.object(render.build, "all_parts", return_value=self.parts):
            items = render.parts_items(DEFAULT, self.stl, self.files)
        self.assertEqual([name for name, _, _ in items], list(manifest.PARTS))

    def test_foot_with_one_lid(self):
        merged = self.parts["left_foot"] + self.parts["left_battery_cap"].translate((0, 0, 80))
        with patch.object(render.build, "all_parts", return_value=self.parts | {"left_foot": merged}):
            with self.assertRaisesRegex(ValueError, "single bare part: left_foot"):
                render.parts_items(DEFAULT, self.stl, self.files)
