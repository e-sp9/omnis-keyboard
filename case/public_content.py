"""Check tracked files and outgoing Markdown or JSON before publication."""

import hashlib
import json
import re
import subprocess
import zipfile
from pathlib import Path

# Keep the denied identifiers themselves out of the public sources.
DENIED = {
    # SHA-256 of uppercase alphanumeric identifiers.
    "13b4db62a3e0ecdc0f85f85e51a0e1774cf6cb898a9a37a2f7c1c70c08b3ca3c",
    "3809c8afc28d5acb16fc2b0548a44620cd197b069db31ed83368ab49e0078137",
    "6b51d6b1e656a3c3f3d894f2c31e370d66c1947afa55f4ef5b3d55c76cf12417",
    "6bb9108b8986ad63920ef00daf42cc1dc14ef95037ea8c1e9ee42311744e5a0c",
    "6e44d8ff177fe239c4a627ed59e60d8ae6eeb395360fe4feb121ffbb9830ca9c",
    "812fabbfeab0b07bbd3671dba803a8153bd7dface666c29cb4b5b4baab43657b",
    "a2b9149b1b132ed90181c69d37bada0a87b1e4841a4fbe844bfefcf65d60bea6",
    "da34ec38cd262df804b731f27c1dee59632abb916c187dc1ae1f9a58cf3c34e7",
    "ee49b52011028d4a448472704b34e37c7c8cf9c56d886efd16d5497f70a3c2c0",
    "f22fc9b51923649507b2f103ce2b1109804e0c747d983375e33a01128f03725c",
    "f91ed0d5c5ee010a488f5c90dd4f4912b7ae067a950e588254e386e940063f08",
    # Retain the original release checks for lowercase, hyphenated tokens.
    "4acc6e465136c7bd067025e9677e1b288ee0be20f01099319497ba4826d64094",
    "55082bf6d9998ed8d1ec7836e0acf74e3d299980cc992066bf29109b6198e88b",
    "8056f86717e1a7b820a4d2adedd4e3ae9a02485e9f8bcb4241eb19c16af8dd4c",
    "23f716ec4c923fadf76ad14890654386c6d1c0d71b47a79cb313873a86389ba6",
}
PRIVATE = re.compile(r"(?<![a-z0-9])(?:board|pcb)[_-]?"
                     r"(?:commits?|rev(?:ision)?|ref|hash|(?:git[_-]?)?sha|repo(?:sitory)?)(?![a-z])"
                     r"|omnis-keyboard-" r"pcb", re.I | re.ASCII)
# ASCII boundaries also catch part numbers next to Japanese text.
PART_NUMBER = re.compile(r"(?<![A-Za-z0-9])C[0-9]{4,8}(?![A-Za-z0-9])")
BINARY = {".png", ".jpg", ".jpeg", ".webp", ".gif", ".stl", ".glb", ".bin", ".3mf"}
TEXT = {".md", ".py", ".rs", ".toml", ".json", ".yaml", ".yml", ".svg", ".txt", ".html",
        ".css", ".js", ".ts", ".xml", ".model", ".config", ".rels"}
MODEL_START = re.compile(r"(?<![A-Za-z0-9])[A-Za-z]+")
MODEL_PART = re.compile(r"[-_\s]*([A-Za-z]+|[0-9]+)")


def model_tokens(text):
    # Start at each word so surrounding prose doesn't become part of the model.
    for start in MODEL_START.finditer(text):
        token = start.group().upper()
        pos = start.end()
        # Bound lookahead in prose. Check each prefix before a package suffix.
        while len(token) < 32 and (part := MODEL_PART.match(text, pos)):
            token += part[1].upper()
            pos = part.end()
            if any(c.isdigit() for c in token):
                yield token
    # Match the original release hashes as well.
    legacy = re.sub(r" +(?=\d)", "", text.lower())
    yield from re.findall(r"[a-z][a-z-]*[0-9][a-z0-9-]*", legacy)


def check_public(value, source="export"):
    """Accept Markdown, JSON text or a JSON-serializable structure. Never echo a match."""
    text = value if isinstance(value, str) else json.dumps(value, ensure_ascii=False)
    if isinstance(value, str) and text.lstrip().startswith(("{", "[")) and "\\u" in text:
        try:
            text += "\n" + json.dumps(json.loads(text), ensure_ascii=False)
        except json.JSONDecodeError:
            pass  # A Markdown document may also start with a bracket.
    if PRIVATE.search(text) or PART_NUMBER.search(text):
        raise ValueError(f"Restricted reference in {source}")
    if any(hashlib.sha256(token.encode()).hexdigest() in DENIED for token in set(model_tokens(text))):
        raise ValueError(f"Restricted identifier in {source}")


def check_text(data, source):
    if data.startswith((b"\xff\xfe", b"\xfe\xff")):
        check_public(data.decode("utf-16"), source)
    elif Path(source).suffix.lower() in TEXT or b"\0" not in data:
        check_public(data.decode("utf-8-sig", errors="replace"), source)


def check_tracked(root: Path):
    paths = subprocess.check_output(["git", "ls-files", "-z"], cwd=root).decode().split("\0")
    for name in filter(None, paths):
        check_public(name, "tracked path")
        path = root / name
        if path.suffix.lower() == ".3mf":
            with zipfile.ZipFile(path) as archive:
                for member in archive.infolist():
                    check_public(member.filename, name)
                    if Path(member.filename).suffix.lower() not in BINARY:
                        check_text(archive.read(member), member.filename)
        elif path.suffix.lower() not in BINARY:
            check_text(path.read_bytes(), name)
