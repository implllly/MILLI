"""Shared factory for single and paired Menagerie chains."""
from copy import deepcopy

import numpy as np
from scipy.spatial.transform import Rotation

from .rig import Chain, DT, add, fmt, quat, yaw


def build(robot):
    files, chains, mounts = {}, [], {}
    from bench.mounted import MountedRig
    from bench.robots import Rig
    two = robot.dual
    source = robot.options["source"]
    pos = robot.options["base_mm"]
    eye = (30, 0, 456) if two else (86, 54, 435)
    model = (Rig if source == "l5" else MountedRig)(source)
    root, spec = model.root(DT), model.spec
    forward = np.subtract((353, 0, 33), eye).astype(float)
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0., 0., 1.])
    right /= np.linalg.norm(right)
    world = root.find("worldbody")
    origin = world.find("body")
    if two:
        world.remove(origin)
        mast = add(world, "body", name="bridge", pos=(.030, 0, 0))
    else:
        mast = origin
        mast.set("pos", fmt(np.asarray(pos)*.001))
    add(mast, "camera", name="head", pos=(0, 0, .456) if two else np.subtract(eye, pos)*.001,
        fovy=53, mode="fixed", xyaxes=np.r_[right, np.cross(right, forward)])
    mounts["head"] = ("bridge" if two else origin.get("name"), "MILLI base mast")
    for side in (("left", "right") if two else ("right",)):
        k = side[0].upper()+"/" if two else ""
        arm = deepcopy(origin) if two else origin
        if two:
            sg = 1 if side == "left" else -1
            arm.set("pos", fmt((.079, sg*.216, .042)))
            arm.set("quat", quat(yaw(-sg*.39)))
            for obj in arm.iter():
                if obj.get("name"):
                    obj.set("name", k+obj.get("name"))
            world.append(arm)
        wrist = k+spec.wrist
        b = arm.find(f".//body[@name='{wrist}']")
        site = b.find("site[@name='"+k+"grasp_center']")
        site.set("name", side+"_tcp")
        site.set("quat", quat(np.asarray(spec.rotation).T))
        key = side+"_wrist" if two else "wrist"
        cam = b.find("camera")
        cam.set("name", key)
        source_name = "Menagerie L5"
        if source == "piper":
            # Fixed RoboTwin center and orientation. Substitute a wider
            # simulated lens to include both pads at a precision grip.
            cam.set("fovy", "67")
            source_name = "RoboTwin wrist / MILLI 67 deg vertical lens"
        elif source == "panda":
            # The straight 37-degree camera misses the TCP. A fixed wedge
            # at the same center tilts the optical axis toward the pads.
            orientation = np.fromstring(cam.get("quat"), sep=" ")
            R = Rotation.from_quat(np.roll(orientation, -1)).as_matrix()
            wedge = Rotation.from_euler("x", -26., degrees=True).as_matrix()
            cam.set("quat", quat(R @ wedge))
            cam.set("fovy", "64")
            source_name = "RoboTwin center / MILLI -26 deg bracket, 64 deg vertical lens"
        mounts[key] = (wrist, source_name)
        pads = tuple(k+f for f in spec.fingers)
        names = tuple(j.get("name") for j in arm.iter("joint"))
        chains.append(Chain(side, wrist, pads, names, spec.sign,
                            robot.options["gap"], tuple(model.home)))
    return root, files, chains, mounts
