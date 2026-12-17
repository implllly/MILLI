"""Engine-native arms with one observation contract and independent drives."""
from copy import deepcopy
from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .optics import Onboard

PLATFORMS = ("ac", "piper", "dual_piper", "l5", "panda", "tianji")
ROOT = Path(__file__).resolve().parents[1]
AC_PATH = ROOT / "workbench/precisioncell/data"
FIXED, PART, DETAIL, GUIDE, LEFT, RIGHT = 1, 2, 4, 8, 16, 32
HANDS = LEFT | RIGHT
DT = .0005


def fmt(values):
    return " ".join(format(float(x), ".15g") for x in values)


def quat(matrix):
    return fmt(np.roll(Rotation.from_matrix(matrix).as_quat(), 1))


def yaw(angle):
    return Rotation.from_euler("z", angle).as_matrix()


def add(node, tag, **kw):
    props = {k: fmt(v) if isinstance(v, (np.ndarray, list, tuple)) else str(v)
             for k, v in kw.items() if v is not None}
    return ET.SubElement(node, tag, props)


@dataclass
class Chain:
    side: str
    wrist: str
    pads: tuple
    joints: tuple
    sign: int
    gap_max: float
    home: tuple
    reverse: bool = False

    @property
    def n(self):
        return len(self.joints)-2

    def fingers(self, gap):
        q = np.clip(gap, 0., self.gap_max) * .5
        if self.reverse:
            q = min(.04, self.gap_max*.5-q)
        return np.array([q, self.sign*q])

    def measure(self, q):
        x = q[0]+self.sign*q[1]
        return self.gap_max-x if self.reverse else x


def configure(root, platform):
    root.find("compiler").set("autolimits", "true")
    root.find("option").attrib.update(timestep=str(DT), integrator="implicitfast",
                                      cone="elliptic", impratio="12", iterations="42",
                                      tolerance="1e-10", gravity="0 0 -9.81")
    for t in ("actuator", "equality", "tendon", "keyframe", "contact", "sensor"):
        for a in root.findall(t):
            root.remove(a)
    if platform == "ac":
        for b in root.findall(".//worldbody//body"):
            if b.find("joint") is None or "finger" in b.find("joint").get("name"):
                continue
            g = b.find("geom")
            add(b, "geom", type="mesh", mesh=g.get("mesh"), group=3, mass=0,
                rgba="0 0 0 0")
    for b in root.findall(".//worldbody//body"):
        name = b.get("name")
        if name == "base_link" or name.endswith("/base_link") or name == "link0":
            who = 0
        elif name.startswith(("left", "L/", "Arm_L", "Link_L")) or name.endswith("_L"):
            who = LEFT
        else:
            who = RIGHT
        for g in b.findall("geom"):
            if g.get("group") != "3" and "collision" not in g.get("class", ""):
                continue
            mask = (FIXED | PART | DETAIL | GUIDE | (HANDS ^ who)) if who else 0
            g.attrib.update(contype=str(who), conaffinity=str(mask), group="3",
                            condim="4", friction="1.1 .001 .00005",
                            solref=".0018 1", solimp=".98 .999 .00015")
    return add(root, "actuator")


def attach(root, chains, platform):
    actuator = configure(root, platform)
    equal = add(root, "equality")
    for chain in chains:
        for i, key in enumerate(chain.joints):
            j = root.find(f".//worldbody//joint[@name='{key}']")
            if i < chain.n:
                # A precision-mode simulated servo. Limits are per-axis.
                j.set("armature", ".035" if platform == "panda" else ".012")
                j.set("frictionloss", "0")
                j.set("damping", ".4")
                power = {"panda": (87, 87, 87, 87, 12, 12, 12),
                         "tianji": (108, 108, 66, 66, 18, 18, 18)}.get(
                             platform, (27, 30, 25, 12, 10, 7))[i]
                kp, kv = ((2300, 63) if i < 3 else (1150, 21)) if chain.n == 6 else (
                    (3400, 105) if i < 4 else (1400, 29))
            else:
                power, kp, kv = 28, 5000, 26
                j.set("damping", "2")
                j.set("armature", ".005")
                j.set("frictionloss", "0")
            add(actuator, "position", name="target/"+key, joint=key, kp=kp, kv=kv,
                forcerange=(-power, power), forcelimited="true")
        add(equal, "joint", joint1=chain.joints[-2], joint2=chain.joints[-1],
            polycoef=(0, chain.sign, 0, 0, 0), solref=".0015 1", solimp=".98 .999 .0001")
        for name in chain.pads:
            b = root.find(f".//body[@name='{name}']")
            for g in b.findall("geom"):
                if g.get("group") == "3":
                    g.attrib.update(condim="6", friction="1.20 .002 .00012", priority="2",
                                    solref=".0014 1", solimp=".96 .999 .00025")


def base(platform):
    """Return a populated MJCF, binary assets, chain descriptors and mounts."""
    if platform not in PLATFORMS:
        raise ValueError("platform must be one of " + str(PLATFORMS))
    files, chains, mounts = {}, [], {}
    if platform == "ac":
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
    elif platform == "tianji":
        from . import marvin
        root, files = marvin.build()
        mounts["head"] = ("Head depth_Link", "Marvin Pro depth housing / assumed FoV")
        for side in ("left", "right"):
            k = side[0].upper()
            wrist = f"Arm_{k}9_Link"
            b = root.find(f".//body[@name='{wrist}']")
            fixed = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0.]])
            add(b, "site", name=side+"_tcp", pos=(0, -.1965, 0), size=".0002",
                quat=quat(fixed.T), rgba="0 0 0 0")
            pads = tuple(f"Arm_{k}{i}_Link" for i in (10, 11))
            names = tuple(f"Joint{i}_{k}" for i in range(1, 8))
            names += tuple(f"Arm_{k}{i}_Joint" for i in (10, 11))
            chains.append(Chain(side, wrist, pads, names, 1, .0814,
                                (0., -.2, .6, -1.85, -.1, 0., 0.), True))
            mounts[side+"_wrist"] = ("Link_"+side.title()+"_wrist",
                                      "Marvin Pro wrist housing / MILLI +18 deg wedge, 77 deg vertical lens")
    else:
        from ethernet.arms import make_root
        two = platform == "dual_piper"
        source = "piper" if two else platform
        pos = {"panda": (-112, -87, 0), "l5": (0, -100, 0),
               "piper": (67, -70, 42)}[source]
        eye = (30, 0, 456) if two else (86, 54, 435)
        head = (eye, (353, 0, 33), 53)
        root, spec, q = make_root(source, DT, base=pos, head=head)
        world = root.find("worldbody")
        origin = world.find("body")
        if two:
            world.remove(origin)
            origin.remove(origin.find("camera[@name='head']"))
            mast = add(world, "body", name="bridge", pos=(.030, 0, 0))
            forward = np.subtract(head[1], eye).astype(float)
            forward /= np.linalg.norm(forward)
            right = np.cross(forward, [0., 0., 1.])
            right /= np.linalg.norm(right)
            add(mast, "camera", name="head", pos=(0, 0, .456), fovy=head[2],
                xyaxes=np.r_[right, np.cross(right, forward)])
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
                                {"piper": .070, "l5": .088, "panda": .080}[source], tuple(q)))
    attach(root, chains, platform)
    return root, files, chains, mounts


def compile_rig(platform, scene=None):
    root, files, chains, mounts = base(platform)
    if scene is not None:
        from .domestic import SCENES, assemble
        from .products import Product
        # A renderer category need not match the Python module name.
        kind = (type(scene).__module__.rsplit(".", 1)[-1], type(scene).__name__)
        if isinstance(scene, Product) or kind in SCENES.values():
            assemble(scene, root)
        else:
            scene.assemble(root)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), files)
    return model, chains, Onboard(model, platform, mounts)
