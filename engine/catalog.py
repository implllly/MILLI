"""Portable MILLI assets. No simulator imports are needed to browse the catalog."""
from dataclasses import dataclass
from pathlib import Path
import json
import re
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1] / "assets"


@dataclass(frozen=True)
class Asset:
    id: str
    category: str
    path: Path

    def metadata(self):
        return json.loads(self.path.with_name("asset.json").read_bytes())

    def tree(self):
        """Give each caller private nodes and resolve resources before assembly."""
        root = ET.parse(self.path).getroot()
        compiler = root.find("compiler")
        if compiler is not None:
            for field in ("meshdir", "texturedir", "assetdir"):
                if field in compiler.attrib:
                    compiler.set(field, (self.path.parent / compiler.get(field)).resolve().as_posix())
        return root

    def task_tree(self):
        """Native observers use collision group 3. Standalone solids use visible group 0."""
        root = self.tree()
        meta = self.metadata()
        # The Ethernet coupon uses the unmounted socket compliance. The
        # production cell then applies its own contact calibration.
        if "task_solimp" in meta:
            for geom in root.iter("geom"):
                geom.set("solimp", meta["task_solimp"])
        group = meta.get("task_geom_group")
        if group is not None:
            for geom in root.iter("geom"):
                geom.set("group", str(group))
        return root


def catalog(directory=ROOT):
    entries = {}
    for manifest in sorted(Path(directory).resolve().glob("*/*/asset.json")):
        folder = manifest.parent
        asset = Asset(folder.name, folder.parent.name, folder / "model.xml")
        meta = asset.metadata()
        if (meta.get("id") != asset.id or meta.get("category") != asset.category
                or not re.fullmatch(r"[a-z][a-z0-9_]*", asset.id)
                or asset.id in entries or not asset.path.is_file()):
            raise ValueError(f"Invalid, duplicate or incomplete MJCF asset: {manifest}")
        entries[asset.id] = asset
    return entries


def part(category, key):
    """Read a built-in component for a calibrated station, keeping its native names."""
    path = ROOT / category / key / "model.xml"
    return Asset(key, category, path).task_tree()
