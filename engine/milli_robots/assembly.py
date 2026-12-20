"""Load the editable robot MJCF. HDF5 remains the original reference snapshot."""
from functools import lru_cache
import xml.etree.ElementTree as ET

import h5py

from engine.catalog import ROOT, Asset
from .rig import Chain


@lru_cache(maxsize=16)
def _validate_snapshot(snapshot, size, modified_ns, key, cameras):
    with h5py.File(snapshot, "r") as h:
        if h.attrs.get("format") != "milli-camera-assembly/3":
            raise ValueError(f"{snapshot}: unsupported robot assembly")
        if h.attrs["robot"] != key or set(h["cameras"]) != set(cameras):
            raise ValueError(f"{snapshot}: wrong robot or camera inventory")
        root = ET.fromstring(h["source/model.xml"].asstr()[()])
        files = {e.attrib["file"] for e in root.iter() if "file" in e.attrib}
        if not files or files != set(h["source/assets"]):
            raise ValueError(f"{snapshot}: incomplete embedded assets")


def build(robot):
    snapshot = robot.folder / robot.options["assembly"]
    stat = snapshot.stat()
    _validate_snapshot(snapshot, stat.st_size, stat.st_mtime_ns, robot.key, tuple(robot.cameras))
    key = robot.key
    path = ROOT / "robots" / key / "model.xml"
    asset = Asset(key, "robots", path)
    root = asset.tree()
    meta = asset.metadata()
    arms = meta["arms"]
    cameras = meta["cameras"]
    sides = ("left", "right") if robot.dual else ("right",)
    if (
        meta["id"] != key
        or set(arms) != set(sides)
        or set(cameras) != set(robot.cameras)
    ):
        raise ValueError(f"{path}: wrong robot, arms or camera inventory")
    chains = [
        Chain(
            side=side,
            home=tuple(robot.options["home"]),
            coupled=robot.options.get("coupled", True),
            **dict(arms[side], joints=tuple(arms[side]["joints"]), pads=tuple(arms[side]["pads"])),
        )
        for side in sides
    ]
    return root, {}, chains, {k: tuple(cameras[k]) for k in robot.cameras}
