"""Paths and serialization shared by the offline reader and evaluator."""
import hashlib
import json
import os
from pathlib import Path
import re
from tempfile import NamedTemporaryFile

ROOT = Path(__file__).resolve().parents[1]
TASKS = (
    "", "rj45", "usb-c", "usb-a", "m3-insert", "m3-drive", "m3-loosen", "m3-return",
    "m3-cycle", "icsp", "ffc", "m2", "din-rail", "terminal", "terminal-release",
    "bearing-lock", "bearing-seat", "circlip", "seal", "seal-transfer", "seal-offset",
    "lens-preload", "lens-seat", "wire-pull", "wire-clips", "wire-ordered",
    "slide-cycle", "slide-extract", "slide-seat", "slide-guide", "gauge-inspect",
    "gauge-lift", "gauge-first", "gauge-seat",
)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def fingerprint(value):
    return hashlib.sha256(dumps(value).encode("utf8")).hexdigest()


def dumps(obj):
    return json.dumps(obj, ensure_ascii=False, allow_nan=False, sort_keys=True, separators=(",", ":"))


def load(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def atomic(path, content):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile("w", encoding="utf8", newline="", dir=path.parent,
                            suffix=".partial", delete=False) as tmp:
        tmp.write(content)
    try:
        os.replace(tmp.name, path)
    finally:
        Path(tmp.name).unlink(missing_ok=True)


def save(path, obj):
    atomic(path, json.dumps(obj, ensure_ascii=False, allow_nan=False, indent=2) + "\n")


def token(name):
    require(isinstance(name, str) and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,79}", name)
            and not re.fullmatch(r"(?i:con|prn|aux|nul|com[0-9]|lpt[0-9])", name),
            f"invalid or non-portable name: {name!r}")
    return name


def local(root, relative):
    """Refuse rooted names, directory traversal, junctions escaping root and symlinks."""
    root = Path(root).resolve()
    require(isinstance(relative, str) and relative and "\\" not in relative and ":" not in relative,
            "relative POSIX path required")
    p = root
    for part in relative.split("/"):
        require(part not in ("", ".", "..") and "\x00" not in part, "unsafe path")
        p = p / part
        require(not p.is_symlink(), "symlink in bundle")
    require(root in p.resolve().parents, "path outside bundle")
    return p


def slug(name):
    clean = re.sub("[^a-z0-9]+", "-", name.lower()).strip("-")
    if len(clean) > 52:
        clean = clean[:40].rstrip("-") + "-" + fingerprint(name)[:10]
    return token(clean)


def task_name(case):
    if case["key"].startswith("life/"):
        return slug(case["key"][5:])
    n = int(case["number"])
    require(0 < n < len(TASKS), "unrecognized task")
    return TASKS[n]


def require_names(names):
    require(isinstance(names, (list, tuple)), "camera list expected")
    require(len({token(n).lower() for n in names}) == len(names), "duplicate camera")
    return tuple(names)
