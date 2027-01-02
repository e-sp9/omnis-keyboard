"""Exercise the byte lock on disposable copies only."""

import json
import os
from pathlib import Path
import shutil
import subprocess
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
        for name in ("stl/right_ball_keeper.stl", "stl/left_corner_module.stl", "stl/build.json", "3mf/04b_left_corner_bezel.3mf",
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

    def test_locked_coupon_is_still_not_a_release_part(self):
        name = "stl/rear_fit_test.stl"
        (self.root / name).touch()
        lock = json.loads((rev0.HERE / "rev0.json").read_text())
        lock["other"][name] = rev0.manifest.digest(self.root / name)
        with patch.object(rev0.json, "loads", return_value=lock):
            self.rejected(name)

    def test_limited_change(self):
        os.environ["OMNIS_ALLOW_REV0_CHANGE"] = "left_corner_module.stl,04a_left_corner_module.3mf"
        self.change("stl/left_corner_module.stl")
        self.change("3mf/04a_left_corner_module.3mf")
        rev0.verify(self.root)
        self.change("stl/build.json")
        self.rejected("build.json")

    def test_core_requires_both_permissions(self):
        for name in ("3mf/01a_left_case.3mf", "stl/right_battery_leaf.stl",
                     "stl/right_ball_keeper.stl", "stl/right_ball_cup.stl", "foam/right_plate.svg"):
            with self.subTest(name=name):
                self.change(name)
                with patch.dict(os.environ, OMNIS_UNLOCK_FROZEN_CORE="1"):
                    self.rejected(name)
                with patch.dict(os.environ, OMNIS_ALLOW_REV0_CHANGE=Path(name).name):
                    self.rejected(name)
                    with patch.dict(os.environ, OMNIS_UNLOCK_FROZEN_CORE="1"):
                        rev0.verify(self.root)
                self.change(name)


class BaseCheck(unittest.TestCase):
    def setUp(self):
        workdir.scratch().mkdir(parents=True, exist_ok=True)
        self.repo = Path(self.enterContext(tempfile.TemporaryDirectory(dir=workdir.scratch())))
        self.git("init", "-q", "-b", "main")
        self.base = self.commit("case/omnis_case/part.py", "case/stl/part.stl", "case/rev0.json",
                                "case/build.py", "case/build_3mf.py", "case/3mf/a.3mf", "case/foam/a.svg")

    def git(self, *args):
        return subprocess.check_output(
            ["git", "-c", "user.name=Test", "-c", "user.email=test@example.org", "-c", "commit.gpgsign=false",
             "-c", "core.hooksPath=/dev/null", *args], cwd=self.repo, text=True).strip()

    def commit(self, *names):
        for name in names:
            path = self.repo / name
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("a") as f:
                f.write("change\n")
        self.git("add", "-Af")
        self.git("commit", "-qm", "test")
        return self.git("rev-parse", "HEAD")

    def test_same_and_unrelated_paths(self):
        rev0.check_base(self.base, "HEAD", repo=self.repo)
        target = self.commit("README.md", "case/README.md", "case/preview/hero.jpg", "firmware/src/lib.rs",
                             "docs/concept.md", "LICENSE.md", ".github/workflows/test.yml")
        self.git("update-ref", "refs/remotes/origin/main", target)
        rev0.check_base(self.base, repo=self.repo)

    def test_every_other_path_requires_revalidation(self):
        start = self.base
        for name in ("case/rev0.json", "case/omnis_case/part.py", "case/stl/part.stl", "case/3mf/a.3mf",
                     "case/foam/a.svg", "case/build.py", "case/build_3mf.py", "case/estimate.py", "case/check.py",
                     "case/new_part.py", "case/preview_new/code.py", "case/plate_timings.json", "new_tool.py"):
            target = self.commit(name)
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, name):
                rev0.check_base(start, target, repo=self.repo)
            start = target

    def test_rename_delete_and_mixed_changes(self):
        self.git("mv", "case/build.py", "README.md")
        self.git("rm", "-q", "case/foam/a.svg")
        target = self.commit("docs/note.md", "case/part name.py", "case/part\nname.py")
        with self.assertRaises(ValueError) as error:
            rev0.check_base(self.base, target, repo=self.repo)
        for name in ("case/build.py", "case/foam/a.svg", "case/part name.py", "case/part\\nname.py"):
            self.assertIn(name, str(error.exception))
        self.assertNotIn("README.md", str(error.exception))

    def test_merge_and_non_ancestor(self):
        self.git("switch", "-qc", "part")
        part = self.commit("case/new_part.py")
        self.git("switch", "-q", "main")
        docs = self.commit("README.md")
        with self.assertRaisesRegex(ValueError, "前進"):
            rev0.check_base(part, docs, repo=self.repo)
        self.git("merge", "-q", "--no-ff", "-m", "merge", "part")
        rev0.check_base(part, "HEAD", repo=self.repo)
        with self.assertRaisesRegex(ValueError, "case/new_part.py"):
            rev0.check_base(docs, "HEAD", repo=self.repo)
        with self.assertRaisesRegex(ValueError, "前進"):
            rev0.check_base("HEAD", docs, repo=self.repo)

    def test_invalid_revisions(self):
        for bad in ("f" * 40, "--help", "HEAD^{tree}", ""):
            for base, target in ((bad, "HEAD"), ("HEAD", bad)):
                with self.subTest(base=base, target=target), self.assertRaises(ValueError):
                    rev0.check_base(base, target, repo=self.repo)
