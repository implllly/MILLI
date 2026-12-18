from xml.etree import ElementTree as ET
import numpy as np
from ...rig import AC_PATH, Chain, add, quat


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
                            (0., 1.8, 1.25, 0., 0., 0.)))
        mounts[side+"_wrist"] = (wrist, "AC-One / dual.json")
    for b in root.findall(".//worldbody//body"):
        if b.find("joint") is None or "finger" in b.find("joint").get("name"):
            continue
        g = b.find("geom")
        add(b, "geom", type="mesh", mesh=g.get("mesh"), group=3, mass=0,
            rgba="0 0 0 0")
    return root, files, chains, mounts
