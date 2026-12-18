from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from ...rig import AC_PATH, Chain, add, base, fmt, quat


def build(spec):
    files, chains, mounts = {}, [], {}
    from model_paths import model_path
    root = ET.parse(AC_PATH/"dual.xml").getroot()
    root.find("compiler").set("meshdir", model_path(AC_PATH))
    mounts["head"] = ("base_link", "AC-One / dual.json")
    for side, offset in (("left", 0), ("right", 10)):
        wrist = f"{side}_link{offset+6}"
        b = root.find(f".//body[@name='{wrist}']")
        # At an upright grip +Y is across the jaws and +Z is out of the part.
        fixed = np.array([[0., 0., -1.], [0., -1., 0.], [-1., 0., 0.]])
        b.find("site").set("quat", quat(fixed.T))
        pads = tuple(f"{side}_link{i+offset}" for i in (7, 8))
        names = tuple(f"{side}_j{i}" for i in range(1, 7))
        names += tuple(f"{side}_finger{i}" for i in (1, 2))
        chains.append(Chain(side, wrist, pads, names, 1, .088,
                            (0., 1.8, 1.25, 0., 0., 0.), coupled=False))
        mounts[side+"_wrist"] = (wrist, "AC-One / dual.json")
    for b in root.findall(".//worldbody//body"):
        if b.find("joint") is None or "finger" in b.find("joint").get("name"):
            continue
        g = b.find("geom")
        add(b, "geom", name="guard_"+b.get("name"), type="mesh", mesh=g.get("mesh"), group=3, mass=0,
            rgba="0 0 0 0")
    return root, files, chains, mounts


# Fixed fixture posture for the second arm on stations with a single moving chain.
PARK = (-.005933090968320176, 1.6899443933443, 1.3497511889662321,
        -1.230603122416829, 0., -.005933090968320176, .018, .018)


def mounted(active="both"):
    """Build the same AC-One, optionally bolting one arm at the parking pose."""
    if active not in ("left", "right", "both"):
        raise ValueError(f"invalid active side {active}")
    root, _, chains, _ = base("ac")
    if active == "both":
        return root
    parked, = (c for c in chains if c.side != active)
    joints = dict(zip(parked.joints, PARK))
    actuator = root.find("actuator")
    for motor in list(actuator):
        if motor.get("joint") in joints:
            actuator.remove(motor)
    for body in root.find("worldbody").iter("body"):
        joint = body.find("joint")
        if joint is None or joint.get("name") not in joints:
            continue
        q = joints[joint.get("name")]
        axis = np.fromstring(joint.get("axis"), sep=" ")
        if joint.get("type") == "slide":
            pos = np.fromstring(body.get("pos"), sep=" ")
            body.set("pos", fmt(pos + q * axis))
            # Parked pads need only a single protective hull.
            for geom in body.findall("geom[@group='3']"):
                body.remove(geom)
            name = body.get("name")
            add(body, "geom", name="guard_"+name, type="mesh", mesh=name,
                mass=0, group=3, rgba="0 0 0 0")
        else:
            initial = Rotation.from_quat(np.roll(np.fromstring(body.get("quat"), sep=" "), -1))
            body.set("quat", quat((initial * Rotation.from_rotvec(q * axis)).as_matrix()))
        body.set("gravcomp", "0")
        for field in ("inertial", "joint", "site"):
            for element in body.findall(field):
                body.remove(element)
    asset = root.find("asset")
    for mesh in list(asset):
        name = mesh.get("name", "")
        if name.startswith(parked.side+"_") and "_hull_" in name:
            asset.remove(mesh)
    return root
