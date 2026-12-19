"""Compose task MJCF from a registered, self-contained robot assembly."""

from copy import deepcopy
from functools import lru_cache
from multiprocessing.util import Finalize
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import h5py

from .rig import Chain


@lru_cache(maxsize=None)
def _source(path, size, modified_ns):
    """Industrial builders pass XML alone to MuJoCo. Keep its meshdir alive
    for the process, without writing into a checkout or sharing mutable XML.
    """
    with h5py.File(path, "r") as h:
        if h.attrs.get("format") != "milli-camera-assembly/3":
            raise ValueError(f"{path}: unsupported robot assembly")
        root = ET.fromstring(h["source/model.xml"].asstr()[()])
        assets = h["source/assets"]
        files = {e.attrib["file"] for e in root.iter() if "file" in e.attrib}
        if not files or files != set(assets):
            raise ValueError(f"{path}: incomplete embedded assets")
        meshes = TemporaryDirectory(prefix="milli-meshes-")
        # Pool workers exit via os._exit and skip TemporaryDirectory's atexit hook.
        Finalize(None, meshes.cleanup, exitpriority=1)
        for name in files:
            if (
                Path(name).name != name
                or name in (".", "..")
                or "\\" in name
                or ":" in name
            ):
                raise ValueError(f"{path}: invalid asset name {name!r}")
            (Path(meshes.name) / name).write_bytes(assets[name][:].tobytes())
        root.find("compiler").set("meshdir", meshes.name)
        arms = {}
        for side, arm in h["arms"].items():
            arms[side] = dict(
                wrist=arm.attrs["wrist"],
                sign=int(arm.attrs["sign"]),
                gap_max=float(arm.attrs["gap_max"]),
                reverse=bool(arm.attrs["reverse"]),
                joints=tuple(arm["joints"].asstr()[:]),
                pads=tuple(arm["pads"].asstr()[:]),
            )
        cameras = {
            key: (cam.attrs["parent"], cam.attrs["calibration"])
            for key, cam in h["cameras"].items()
        }
        return h.attrs["robot"], root, arms, cameras


def build(robot):
    path = robot.folder / robot.options["assembly"]
    stat = path.stat()
    key, root, arms, cameras = _source(path, stat.st_size, stat.st_mtime_ns)
    sides = ("left", "right") if robot.dual else ("right",)
    if (
        key != robot.key
        or set(arms) != set(sides)
        or set(cameras) != set(robot.cameras)
    ):
        raise ValueError(f"{path}: wrong robot, arms or camera inventory")
    chains = [
        Chain(
            side=side,
            home=tuple(robot.options["home"]),
            coupled=robot.options.get("coupled", True),
            **arms[side],
        )
        for side in sides
    ]
    return deepcopy(root), {}, chains, {k: cameras[k] for k in robot.cameras}
