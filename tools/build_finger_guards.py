"""Rebuild the PiPER and L5 fingers from the visual meshes embedded in robot.h5.

Run python -m tools.build_finger_guards [piper dual_piper l5] using MuJoCo 3.16.0.
Distances in the profile construction are millimetres. Source MJCF uses metres.
"""

import argparse
import hashlib
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import h5py
import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from engine.milli_robots import resolve
from tools.check_robot_assets import read

ROBOTS = ("piper", "dual_piper", "l5")


def metres(v):
    return " ".join(f"{x * 0.001:.10g}" for x in v)


def profile(m, name, l5):
    """Use transverse, outward and proximal axes, with zero at the old tip."""
    body = m.body(name).id
    (i,) = np.flatnonzero((m.geom_bodyid == body) & (m.geom_group == 2))
    k = m.geom_dataid[i]
    v, f = m.mesh_vertadr[k], m.mesh_faceadr[k]
    vertices = m.mesh_vert[v : v + m.mesh_vertnum[k]].astype(float)
    faces = m.mesh_face[f : f + m.mesh_facenum[k]]
    rotation = Rotation.from_quat(np.roll(m.geom_quat[i], -1)).as_matrix()
    local = (vertices @ rotation.T + m.geom_pos[i]) * 1000.0
    side = 1 if name.endswith("7") else -1
    if l5:
        axes = np.array([[0, 0, 1], [0, side, 0], [-1, 0, 0]])
        origin = np.array([70.0, -side * 25.0, 0.0])
    else:
        axes = np.array([[1, 0, 0], [0, 0, -1], [0, -side, 0]])
        origin = np.zeros(3)
    return (local - origin) @ axes.T, faces, axes, origin


def section(vertices, faces, axis, level):
    start = vertices[faces.ravel()]
    end = vertices[faces[:, [1, 2, 0]].ravel()]
    hit = (start[:, axis] < level) & (end[:, axis] >= level)
    start = start[hit]
    delta = end[hit] - start
    ratio = (level - start[:, axis]) / delta[:, axis]
    return start + delta * ratio[:, None]


def slices(vertices, faces, cuts):
    """Include triangle intersections on both sides of every split."""
    lower = np.empty((0, 3))
    zmin = -np.inf
    for z in (*cuts, np.inf):
        inside = vertices[(vertices[:, 2] >= zmin) & (vertices[:, 2] < z)]
        upper = section(vertices, faces, 2, z)
        yield np.vstack([lower, inside, upper])
        lower, zmin = upper, z


def hulls(vertices, faces, l5):
    # Keep the broad root separate from the narrow working end. A single hull
    # bridges the gripping space and fouls the opposite rack on the L5.
    cuts = (14, 34, 54, 69, 76, 85.59) if l5 else (8, 27, 46, 61, 66)
    tip = vertices[:, 2].min()
    for i, points in enumerate(slices(vertices, faces, cuts)):
        if l5 and i == len(cuts):
            # The two sliding racks pass on opposite sides of the centreline.
            seam = section(vertices, faces, 1, 8.5)
            seam = seam[seam[:, 2] >= cuts[-1]]
            yield np.vstack([points[points[:, 1] < 8.5], seam])
            points = np.vstack([points[points[:, 1] >= 8.5], seam])
        # Leave the flat contact plane and bottom edge to the pad boxes.
        points[:, 1] = np.maximum(points[:, 1], 0.20 if l5 else 0.08)
        points[:, 2] = np.maximum(points[:, 2], tip + 0.08)
        yield points


def fit_finger(root, m, name, l5):
    body = root.find(f".//body[@name='{name}']")
    guard_name = name + "/guard"
    for child in body.findall(f"body[@name='{guard_name}']"):
        body.remove(child)
    tip, inner = body.findall("geom[@group='3']")
    vertices, faces, axes, origin = profile(m, name, l5)
    bottom = round(vertices[:, 2].min(), 5)
    # Contact planes remain on the two prismatic finger bodies. The gripper
    # interface uses them as rectangular grasping surfaces in both domains.
    offset = 25 - abs(m.body(name).pos[1] * 1000) if l5 else 0.001
    near, far = (40.0, 70.0) if l5 else (30.0, 60.0)
    for pad, label, start, stop, width, depth in (
        (tip, "pad_tip", bottom, near, 5.25 if l5 else 10.0, 1.6 if l5 else 4.0),
        (inner, "pad_inner", near, far, 18.0 if l5 else 15.0, 4.0 if l5 else 5.0),
    ):
        center = np.array([0.0, (offset + depth) / 2, (start + stop) / 2])
        half = np.array([width, (depth - offset) / 2, (stop - start) / 2])
        pad.set("name", f"{name}/{label}")
        pad.set("pos", metres(center @ axes + origin))
        pad.set("size", metres(half @ abs(axes)))
    guard = ET.SubElement(body, "body", name=guard_name)
    asset = root.find("asset")
    for i, points in enumerate(hulls(vertices, faces, l5)):
        key = f"finger_guard_{name.split('/')[-1]}_{i}"
        if asset.find(f"mesh[@name='{key}']") is None:
            local = np.unique((points @ axes + origin).round(5), axis=0)
            corners = local[ConvexHull(local).vertices]
            ET.SubElement(asset, "mesh", name=key, vertex=metres(corners.ravel()))
        ET.SubElement(
            guard,
            "geom",
            name=f"{name}/guard_{i}",
            type="mesh",
            mesh=key,
            group="3",
            mass="0",
            contype=tip.get("contype"),
            conaffinity=tip.get("conaffinity"),
            condim="4",
            friction="1.1 .001 .00005",
            solref=".0018 1",
            solimp=".98 .999 .00015",
        )


def rebuild(robot, output):
    path = resolve(robot).folder / "robot.h5"
    old, standby = read(path)
    with h5py.File(path) as src:
        root = ET.fromstring(src["source/model.xml"].asstr()[()])
        asset = root.find("asset")
        for node in asset.findall("mesh"):
            if node.get("name", "").startswith("finger_guard_"):
                asset.remove(node)
        for arm in src["arms"].values():
            for name in arm["pads"].asstr()[:]:
                fit_finger(root, old, name, robot == "l5")
        ET.indent(root)
        xml = ET.tostring(root, encoding="unicode")
        files = {k: v[:].tobytes() for k, v in src["source/assets"].items()}
        model = mj.MjModel.from_xml_string(xml, assets=files)
        d = mj.MjData(model)
        d.qpos[:] = standby.qpos
        d.ctrl[:] = standby.ctrl
        mj.mj_forward(model, d)
        if d.ncon or d.warning.number.any():
            raise ValueError(f"{robot}: invalid standby")
        mask = int(src.attrs["mask"])
        state = np.empty((1, mj.mj_stateSize(model, mask)))
        mj.mj_getState(model, d, state[0], mask)
        model_bytes = np.empty(mj.mj_sizeModel(model), dtype=np.uint8)
        mj.mj_saveModel(model, None, model_bytes)
        with h5py.File(output, "w") as dst:
            dst.attrs.update(src.attrs)
            dst.attrs["model_sha256"] = hashlib.sha256(model_bytes).hexdigest()
            for key in ("arms", "cameras", "provenance", "source"):
                src.copy(key, dst)
            dst["source/model.xml"][()] = xml
            dst.create_dataset(
                "model", data=model_bytes, compression="gzip", compression_opts=1
            )
            dst.create_dataset("state", data=state)
    read(output)
    print(robot, model.ngeom, model.nmesh, model.nbody, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robots", nargs="*", default=ROBOTS)
    args = parser.parse_args()
    for robot in args.robots:
        if robot not in ROBOTS:
            parser.error(f"unsupported model {robot}")
        path = resolve(robot).folder / "robot.h5"
        with tempfile.TemporaryDirectory(dir=path.parent) as temp:
            candidate = Path(temp) / path.name
            rebuild(robot, candidate)
            os.replace(candidate, path)


if __name__ == "__main__":
    main()
