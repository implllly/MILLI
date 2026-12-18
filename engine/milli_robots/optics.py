"""Camera contract for registered rigs. A policy cannot request a camera pose."""
from dataclasses import dataclass
from pathlib import Path
from types import MappingProxyType
import json
import math

import numpy as np

from . import resolve

AC = Path(__file__).resolve().parents[1] / "workbench/precisioncell/data/dual.json"
SINGLE = ("head", "wrist")
DUAL = ("head", "left_wrist", "right_wrist")


@dataclass(frozen=True)
class Lens:
    key: str
    parent: str
    camera_id: int
    K640: tuple
    calibration: str

    def sample(self, data):
        """Camera to world, Blender / MuJoCo convention, forward along -Z."""
        i = self.camera_id
        return {"name": self.key, "K": self.K640,
                "xyz": data.cam_xpos[i].tolist(),
                "R": data.cam_xmat[i].reshape(3, 3).tolist()}


def optical_matrix(fovy):
    f = 240 / math.tan(math.radians(fovy / 2))
    return f, f, 319.5, 239.5


class Onboard:
    def __init__(self, model, platform, mounts):
        robot = resolve(platform)
        keys = robot.cameras
        calibration = robot.options.get("intrinsics")
        if tuple(mounts) != keys or model.ncam != len(keys):
            raise ValueError("camera inventory does not match platform")
        factory = json.loads(AC.read_text(encoding="utf-8")) if calibration == "ac" else {}
        self.keys = keys
        cameras = {}
        for k in keys:
            parent, source = mounts[k]
            i = model.camera(k).id
            if (model.cam_mode[i] != 0 or not model.cam_bodyid[i] or
                    model.body(int(model.cam_bodyid[i])).name != parent):
                raise ValueError("expected a fixed camera on " + parent)
            K = factory[k]["K"] if factory else optical_matrix(model.cam_fovy[i])
            if calibration == "l5" and k == "wrist":
                # Native 1280x720, central 960x720 crop delivered as 4:3.
                f = model.cam_intrinsic[i, :2] * model.cam_resolution[i] / model.cam_sensorsize[i]
                K = (float(f[0])*2/3, float(f[1])*2/3, 319.5, 239.5)
            cameras[k] = Lens(k, parent, i, tuple(K), source)
        self.cameras = MappingProxyType(cameras)

    def poses(self, data):
        return [self.cameras[k].sample(data) for k in self.keys]

    def validate(self, images, width):
        if set(images) != set(self.keys):
            raise ValueError("extra or missing policy camera")
        for k in self.keys:
            image = images[k]
            if image.shape != (width*3//4, width, 3) or image.dtype != np.uint8:
                raise ValueError("invalid RGB from " + k)
        return {k: images[k] for k in self.keys}
