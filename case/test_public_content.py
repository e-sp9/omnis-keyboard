"""Release checks also apply to documents generated outside the repository."""

import hashlib
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest.mock import patch

import check_release
from public_content import DENIED, check_public, check_tracked


class PublicContent(unittest.TestCase):
    def test_tracked_files(self):
        check_release.public_sources()

    def test_nested_private_fields(self):
        for prefix in ("board", "pcb"):
            for suffix in ("commit", "commits", "rev", "revision", "ref", "hash", "sha", "git_sha"):
                snake = prefix + "_" + suffix
                camel = prefix + suffix.title().replace("_", "")
                for key in (snake, snake.upper(), camel):
                    with self.subTest(key=key), self.assertRaisesRegex(ValueError, "Restricted reference"):
                        check_public({"renders": [{"source": {key: "abc123"}}]})

    def test_repository_url(self):
        with self.assertRaises(ValueError):
            check_public("[source](https://example.org/omnis-keyboard-" "pcb/tree/main)")

    def test_part_numbers(self):
        for digits in ("1234", "12345678"):
            with self.subTest(digits=digits), self.assertRaises(ValueError):
                check_public("部品C" + digits + "を使う")

    def test_denied_digests(self):
        self.assertGreaterEqual(len(DENIED), 13)
        for digest in DENIED:
            self.assertRegex(digest, r"^[0-9a-f]{64}\Z")

    def test_model_in_markdown_and_json(self):
        serials = range(339, 342)
        denied = {hashlib.sha256(f"FAKEMOD{n}".encode()).hexdigest() for n in serials}
        with patch("public_content.DENIED", denied):
            check_public("FAKE-MOD-342")
            for n in serials:
                models = (f"FAKE-MOD-{n}", f"FAKE_MOD_{n}", f"FAKEMOD{n}", f"fake mod {n}", f"Fake-Mod{n}AB")
                for model in models:
                    for value in (f"部品 {model} を使う", {"parts": [model]}):
                        with self.subTest(value=value), self.assertRaisesRegex(ValueError, "Restricted identifier"):
                            check_public(value)

    def test_public_specs(self):
        check_public({"PRIMARY_SPECS": {"key": "C1", "fingerprint": "0837df419892",
                                        "commits": ["c5456944abcd" + "e" * 28, "C5456944abcd"]}})


class TrackedContent(unittest.TestCase):
    number = b"C" + b"160394"
    png = b"\x89PNG\r\n\x1a\n\x00 " + number + b" \xff"

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)

    def check_files(self):
        names = "\0".join(p.name for p in self.root.iterdir()) + "\0"
        with patch("public_content.subprocess.check_output", return_value=names.encode()):
            check_tracked(self.root)

    def test_binary_files(self):
        (self.root / "photo.jpg").write_bytes(b"\xff\xd8\xff\xda " + self.number + b" \xff\xd9")
        (self.root / "plate.PNG").write_bytes(self.png)
        for suffix in ("jpeg", "webp", "stl", "glb", "bin"):
            (self.root / f"sample.{suffix}").write_bytes(b"\0 " + self.number + b" \0")
        self.check_files()

    def test_text_files(self):
        for suffix in ("svg", "json"):
            path = self.root / f"sample.{suffix}"
            path.write_bytes(self.sample(suffix))
            with self.subTest(suffix=suffix), self.assertRaisesRegex(ValueError, "Restricted reference"):
                self.check_files()
            path.unlink()

    def sample(self, suffix):
        if suffix == "json":
            return b'{"id":"' + self.number + b'"}'
        return b'<item id="' + self.number + b'"/>'

    def test_project_thumbnail_and_text(self):
        project = self.root / "plate.3mf"
        for suffix in ("config", "model", "json", "rels", "svg"):
            with zipfile.ZipFile(project, "w") as archive:
                archive.writestr("Metadata/plate_1.png", self.png)
                archive.writestr("3D/object.model", "<model/>")
            self.check_files()
            with zipfile.ZipFile(project, "a") as archive:
                archive.writestr(f"Metadata/data.{suffix}", self.sample(suffix))
            with self.subTest(suffix=suffix), self.assertRaisesRegex(ValueError, "Restricted reference"):
                self.check_files()
