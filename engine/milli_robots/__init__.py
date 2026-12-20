"""Internal, dependency-free robot discovery. Simulation code loads on demand only."""
from dataclasses import dataclass
from functools import lru_cache
from hashlib import sha256
from importlib import import_module
import json
import math
from pathlib import Path
import re
from types import MappingProxyType


@dataclass(frozen=True)
class Robot:
    key: str
    folder: Path
    order: int
    enabled: bool
    dof: int
    standby: tuple
    effort: tuple
    lift: float
    industrial: tuple
    everyday: tuple
    options: MappingProxyType

    @property
    def dual(self):
        return len(self.standby) == 2

    @property
    def cameras(self):
        return ("head", "left_wrist", "right_wrist") if self.dual else ("head", "wrist")

    def accepts(self, domain, task):
        if domain not in ("industrial", "everyday"):
            raise ValueError(f"unknown domain {domain}")
        rows = getattr(self, domain)
        return self.enabled and bool(rows) and (task is None or rows == ("*",) or task in rows)

    def adapter(self):
        return import_module(f"{__name__}.models.{self.key}.adapter")


def _vector(values, n):
    if not isinstance(values, list) or len(values) != n or not all(
            type(v) in (float, int) and math.isfinite(v) for v in values):
        raise ValueError(f"expected {n} finite numbers")
    return tuple(values)


# The single-arm connector fixtures have calibrated mounts for these models.
# This bounds what a manifest can claim. Task builders never use this table.
_SINGLE_MOUNTS = {"piper", "l5", "panda"}


def _read(path):
    key = path.parent.name
    if not re.fullmatch("[a-z][a-z0-9_]*", key):
        raise ValueError("invalid robot directory")
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("expected a JSON object")
    enabled = data.pop("enabled", True)
    order = data.pop("order", 100)
    if type(enabled) is not bool or type(order) is not int:
        raise ValueError("invalid enabled or order")
    effort = data.pop("effort")
    n = len(effort)
    if n not in (6, 7) or min(_vector(effort, n)) <= 0:
        raise ValueError("expected six or seven positive joint effort limits")
    standby = tuple(_vector(q, n) for q in data.pop("standby"))
    if len(standby) not in (1, 2):
        raise ValueError("expected one or two chains")
    lift, = _vector([data.pop("balcony_lift", 0.)], 1)
    industrial = data.pop("industrial", [])
    everyday = data.pop("everyday", [])
    for rows, valid in ((industrial, lambda i: type(i) is int and 1 <= i <= 33),
                        (everyday, lambda i: isinstance(i, str) and re.fullmatch("life/[a-z0-9-]+", i))):
        if not isinstance(rows, list) or (rows != ["*"] and not all(map(valid, rows))) or len(set(rows)) != len(rows):
            raise ValueError("invalid task selection")
    options = data.pop("options", {})
    if data or not isinstance(options, dict):
        raise ValueError(f"invalid robot options or unknown fields {tuple(data)}")
    if enabled and "assembly" in options:
        if options["assembly"] != "robot.h5" or not (path.parent/"robot.h5").is_file():
            raise ValueError("missing registered robot.h5")
        _vector(options["home"], n)
        if type(options.get("coupled", True)) is not bool:
            raise ValueError("invalid gripper coupling")
    if enabled and industrial and key != "ac":
        if key not in _SINGLE_MOUNTS or len(standby) != 1 or not set(industrial) <= {1, 2, 3, 9}:
            raise ValueError(f"no calibrated industrial mount for {key} on {industrial}")
    if enabled and not (path.parent/"adapter.py").is_file():
        if not (path.parent/"model.xml").is_file():
            raise ValueError("missing adapter.py or model.xml")
        if not {"chains", "mounts"} <= options.keys():
            raise ValueError("XML robots need chains and mounts")
    return Robot(key, path.parent, order, enabled, n, standby, tuple(effort), lift,
                 tuple(industrial), tuple(everyday), MappingProxyType(options))


def discover(root):
    result = []
    for path in sorted(root.glob("*/robot.json")):
        if path.parent.name.startswith((".", "_")):
            continue
        try:
            result.append(_read(path))
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"{path}: {exc}") from exc
    return MappingProxyType({s.key: s for s in sorted(result, key=lambda x: (x.order, x.key))})


# A process sees one immutable roster, independent of cwd, CLI flags and policy plugins.
MODELS = discover(Path(__file__).resolve().parent / "models")


def available(domain=None, task=None):
    return tuple(k for k, s in MODELS.items() if s.enabled and
                 (domain is None or s.accepts(domain, task)))


def resolve(key, domain=None, task=None):
    spec = MODELS.get(key)
    if spec is None or not spec.enabled or (domain and not spec.accepts(domain, task)):
        raise ValueError(f"{key} is unavailable for {domain or 'robot'} {task or ''}".strip())
    return spec


@lru_cache(maxsize=512)
def _file_digest(path, size, modified_ns):
    """Reuse unchanged mesh hashes across plan builds in one process."""
    data = path.read_bytes()
    if path.suffix.lower() in {".py", ".xml", ".json", ".obj", ".urdf"}:
        data = data.replace(b"\r\n", b"\n")
    return sha256(data).hexdigest()


def _model_files(robot):
    """Use stable logical names, independent of checkout and asset locations."""
    here = Path(__file__).resolve().parent
    engine = here.parent
    for path in here.glob("*.py"):
        yield "shared/" + path.name, path
    roots = {"model": robot.folder}
    if robot.options.get("assembly"):
        from engine.catalog import ROOT
        roots["mjcf"] = ROOT / "robots" / robot.key
        yield "shared/catalog.py", engine / "catalog.py"
    if robot.key in _SINGLE_MOUNTS and robot.industrial:
        # The connector stations use the source gripper dimensions for IK.
        yield "bench/robots.py", engine / "bench/robots.py"
    if robot.key == "ac" or robot.options.get("intrinsics") == "ac":
        roots["ac"] = engine / "workbench/precisioncell/data"
    for prefix, root in roots.items():
        if not root.is_dir():
            raise FileNotFoundError(root)
        for path in root.rglob("*"):
            rel = path.relative_to(root)
            if ("__pycache__" in rel.parts or any(p.startswith(".") for p in rel.parts)
                    or path.suffix.lower() in {".pyc", ".md"} or not path.is_file()):
                continue
            if prefix == "ac" and path.suffix.lower() not in {".xml", ".stl", ".json", ".png"}:
                continue
            yield f"{prefix}/{rel.as_posix()}", path


def robot_digest(key):
    """Bind a plan to the active manifest, rig, controls and source assets.

    This requires no simulator imports or model downloads.
    """
    robot = resolve(key)
    spec = dict(vars(robot), options=dict(robot.options))
    del spec["folder"]
    files = {}
    for name, path in _model_files(robot):
        stat = path.stat()
        files[name] = _file_digest(path, stat.st_size, stat.st_mtime_ns)
    encoded = json.dumps([spec, files], sort_keys=True, separators=(",", ":"), allow_nan=False)
    return sha256(encoded.encode("utf-8")).hexdigest()
