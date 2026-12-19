"""Engine-native arms with one observation contract and independent drives."""
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from . import resolve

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
    coupled: bool = True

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


def configure(root, robot):
    root.find("compiler").set("autolimits", "true")
    if root.find("option") is None:
        add(root, "option")
    root.find("option").attrib.update(timestep=str(DT), integrator="implicitfast",
                                      cone="elliptic", impratio="12", iterations="42",
                                      tolerance="1e-10", gravity="0 0 -9.81")
    for t in ("actuator", "equality", "tendon", "keyframe", "contact", "sensor"):
        for a in root.findall(t):
            root.remove(a)
    # Embedded MJCF already assigns collision masks to individual geoms.
    # A disabled base and its collidable camera stand share a body.
    if robot.options.get("assembly"):
        return add(root, "actuator")
    for b in root.findall(".//worldbody//body"):
        name = b.get("name", "")
        explicit = robot.options.get("collision_sides", {}).get(name)
        if explicit is not None:
            who = {"left": LEFT, "right": RIGHT, "fixed": 0}[explicit]
        elif name == "base_link" or name.endswith("/base_link") or name == "link0":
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


def drive_gains(dof):
    """Proportional and damping gains in joint coordinates, including both slides."""
    axes = [(2300, 63)]*3 + [(1150, 21)]*3 if dof == 6 else [(3400, 105)]*4 + [(1400, 29)]*3
    return (*axes, (5000, 26), (5000, 26))


def attach(root, chains, robot):
    actuator = configure(root, robot)
    equal = add(root, "equality")
    for chain in chains:
        gains = drive_gains(chain.n)
        for i, key in enumerate(chain.joints):
            kp, kv = gains[i]
            j = root.find(f".//worldbody//joint[@name='{key}']")
            if j is None:
                raise ValueError(f"{robot.key}: unknown joint {key}")
            if i < chain.n:
                # A precision-mode simulated servo. Limits are per-axis.
                j.set("armature", str(robot.options.get("armature", .012)))
                j.set("frictionloss", "0")
                j.set("damping", ".4")
                power = robot.effort[i]
            else:
                power = 28
                j.set("damping", "2")
                j.set("armature", ".005")
                j.set("frictionloss", "0")
            add(actuator, "position", name="target/"+key, joint=key, kp=kp, kv=kv,
                inheritrange=1, ctrllimited="true", forcerange=(-power, power), forcelimited="true")
        if chain.coupled:
            add(equal, "joint", joint1=chain.joints[-2], joint2=chain.joints[-1],
                polycoef=(0, chain.sign, 0, 0, 0), solref=".0015 1", solimp=".98 .999 .0001")
        for name in chain.pads:
            b = root.find(f".//body[@name='{name}']")
            if b is None:
                raise ValueError(f"{robot.key}: unknown pad body {name}")
            for g in b.findall("geom"):
                if g.get("group") == "3":
                    g.attrib.update(condim="6", friction="1.20 .002 .00012", priority="2",
                                    solref=".0014 1", solimp=".96 .999 .00025")


def _xml(robot):
    """Simple MJCF rigs need no executable adapter."""
    root = ET.parse(robot.folder/"model.xml").getroot()
    compiler = root.find("compiler")
    if compiler is None:
        compiler = ET.SubElement(root, "compiler")
    for field in ("meshdir", "texturedir"):
        compiler.set(field, str((robot.folder/compiler.get(field, ".")).resolve()))
    chains = [Chain(**row) for row in robot.options["chains"]]
    mounts = {key: (robot.options["mounts"][key], "model.xml") for key in robot.cameras}
    return root, {}, chains, mounts


def base(platform):
    """Return a fresh MJCF tree, mesh bytes, chains and fixed camera mounts."""
    robot = resolve(platform)
    factory = robot.adapter().build if (robot.folder/"adapter.py").exists() else _xml
    root, files, chains, mounts = factory(robot)
    sides = ("left", "right") if robot.dual else ("right",)
    if tuple(c.side for c in chains) != sides or tuple(mounts) != robot.cameras:
        raise ValueError(f"{platform}: invalid chain or camera ordering")
    for chain in chains:
        if (chain.n != robot.dof or len(chain.home) != chain.n or len(chain.pads) != 2
                or chain.sign not in (-1, 1) or not 0 < chain.gap_max < 1
                or len(set(chain.joints)) != len(chain.joints)):
            raise ValueError(f"{platform}: invalid {chain.side} chain")
    attach(root, chains, robot)
    return root, files, chains, mounts


@lru_cache(maxsize=None)
def _schema(platform):
    _, _, chains, mounts = base(platform)
    return tuple(chains), mounts


def onboard_for(model, platform):
    """Resolve the camera inventory of a rig after compiling a mounted station."""
    from .optics import Onboard
    return Onboard(model, platform, _schema(platform)[1])


def chains_for(model, platform):
    """Resolve installed chains by name, including a single active side of a dual rig."""
    installed = []
    for chain in _schema(platform)[0]:
        joint_ids = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, name) for name in chain.joints]
        if max(joint_ids) < 0:
            continue  # a parked arm is a fixed part of the station
        if min(joint_ids) < 0:
            raise ValueError(f"{platform}: incomplete {chain.side} chain")
        installed.append(chain)
    if not installed:
        raise ValueError(f"{platform}: no robot joints in this model")
    return tuple(installed)


def compile_model(platform, populate=None):
    """Both scene families can attach fixtures to the same robot asset."""
    from .optics import Onboard
    root, files, chains, mounts = base(platform)
    if populate is not None:
        populate(root)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), files)
    return model, chains, Onboard(model, platform, mounts)
