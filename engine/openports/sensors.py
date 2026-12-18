"""Mounted pinhole calibration and deterministic frustum checks. No camera follows the goal."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np


@dataclass(frozen=True)
class Camera:
    name: str
    parent: str
    reference: tuple
    K: tuple
    position_m: tuple
    quat_wxyz: tuple
    model: str

    def project(self, d, points):
        cam = d.camera(self.name)
        z = (np.atleast_2d(points) * 0.001 - cam.xpos) @ cam.xmat.reshape(3, 3) * [1.0, -1.0, -1.0]
        uv = z[:, :2] / np.maximum(z[:, 2:], 1.0e-8) * self.K[:2] + self.K[2:]
        return uv, z[:, 2]

    def shape(self, width):
        w, h = self.reference
        return round(width * h / w), width, 3

    def check(self, d, points):
        px, depth = self.project(d, points)
        size = np.array(self.reference)
        margin = np.minimum((px + 0.5) / size, (size - 0.5 - px) / size).min(1)
        margin[depth < 0.006] = -1.0
        return dict(
            px=px.round(4).tolist(),
            margin=float(margin.min()),
            fraction=float((margin >= 0.0).mean()),
            distance_mm=(1.0e3 * depth).round(3).tolist(),
        )


def built_in(v, name):
    m = v.m
    if name not in v.cameras:
        raise ValueError('only mounted cameras can be requested')
    lens = v.onboard.cameras[name]
    i = lens.camera_id
    return Camera(name, lens.parent, (640, 480), lens.K640,
                  tuple(m.cam_pos[i]), tuple(m.cam_quat[i]), lens.calibration)


def sight(v, d, camera, pts):
    """Count only arm visual surfaces occluding targets in the calibrated field of view."""
    result = camera.check(d, pts)
    hit = np.zeros(1, np.int32)
    groups = np.array([0, 0, 1, 0, 0, 0], np.uint8)
    eye = d.camera(camera.name).xpos
    body = v.m.body(camera.parent).id
    hits = []
    for p in pts:
        vec = p * 0.001 - eye
        dist = np.linalg.norm(vec)
        t = mj.mj_ray(v.m, d, eye, vec / dist, groups, 1, body, hit)
        hits.append(v.m.body(v.m.geom_bodyid[hit[0]]).name if 0.0 <= t < dist - 0.0001 else None)
    result['arm_in_front'] = hits
    return result
