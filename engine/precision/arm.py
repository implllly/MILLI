"""AC-One assembly for the vertical manipulation benchmark (metres, radians).

The left arm is parked. The right arm retains its URDF mass tensors, six
driven revolutes and two driven slides. Only pad and finger geometry couples
to the task. The arm links are unmodified visual meshes. Consequently this
workcell is for local unobstructed motions, not obstacle avoidance.
"""

from engine.milli_robots.models.ac.adapter import mounted
from engine.milli_robots.rig import drive_gains
from math import acos, atan2, cos, hypot, pi, sin, sqrt
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np


ASSETS = Path(__file__).resolve().parents[1] / "assets" / "acone"
BASE_Z = 0.085
TCP_X = 0.15297
TCP_Y = 0.001786
PAD_DEPTH = 0.002
ARM_NAMES = tuple(f"right_j{i}" for i in range(1, 7))
FINGER_NAMES = ("right_finger1", "right_finger2")
CONTROL_NAMES = ARM_NAMES + FINGER_NAMES
PAD_NAMES = ("right_pad1", "right_pad2")
KP, KV = zip(*drive_gains(6))


def vertical_ik(xyz):
    """Closed form elbow-up right-arm IK for vertical, world Y-closing jaws."""
    x, y, z = xyz
    dx, dy = x + 0.01602, y + 0.25 - TCP_Y
    yaw = atan2(dy, dx)
    r = hypot(dx, dy) - 0.02
    h = z - (BASE_Z + 0.0215 + 0.04) + 0.06775 + 0.02895 + TCP_X
    a, b = 0.264, hypot(0.245, 0.056)
    c = (r * r + h * h - a * a - b * b) / (2 * a * b)
    if not -1 <= c <= 1:
        raise ValueError(f"TCP outside AC-One reach: {xyz}")
    delta = acos(c)
    shoulder = pi - atan2(h, r) - atan2(b * sqrt(1 - c * c), a + b * c)
    elbow = pi - atan2(0.056, 0.245) - delta
    return (yaw, shoulder, elbow, shoulder - elbow - pi / 2, 0., yaw)


def _add(parent, tag, **attrs):
    def encode(x):
        return " ".join(map(str, x)) if isinstance(x, (tuple, list, np.ndarray)) else str(x)
    return ET.SubElement(parent, tag, {k: encode(v) for k, v in attrs.items()})


def add_arm(root, *, visual=False, fingers="stl"):
    """Mount the canonical AC-One in the precision fixture with its left arm parked."""
    if fingers not in ("pad", "stl"):
        raise ValueError(fingers)
    rig = mounted("right")
    world, asset = rig.find("worldbody"), rig.find("asset")
    root.find("compiler").set("meshdir", rig.find("compiler").get("meshdir"))
    for body in world.iter("body"):
        name = body.get("name")
        for g in body.findall("geom"):
            if g.get("group") == "2" and visual:
                continue
            # The metrology fixture only collides with the two fingers.
            if (fingers == "stl" and g.get("group") == "3"
                    and name in ("right_link17", "right_link18")):
                g.attrib.update(contype="2", conaffinity="1")
            else:
                body.remove(g)
        if fingers == "pad" and name in ("right_link17", "right_link18"):
            i = 6 if name == "right_link17" else 7
            xyz = np.fromstring(body.get("pos"), sep=" ")
            # Replace the sloped final 4 mm of each URDF fingertip with a
            # flat contact patch. Its inner plane sits at +/- slide w.r.t.
            # the TCP. No equality constraints, suction, or object coupling.
            sign = 1 if i == 6 else -1
            y_inner = TCP_Y - xyz[1]
            _add(body, "geom", name=PAD_NAMES[i-6], type="box",
                 pos=(TCP_X - xyz[0], y_inner + sign * .0012, -xyz[2]),
                 size=(PAD_DEPTH, .0012, .0045), rgba=".31 .35 .37 1",
                 friction="1.1 .001 .00005", condim=4, contype=1, conaffinity=1,
                 solref=".002 1", solimp=".99 .999 .0001")
            # Taper away from the workpiece behind the contact patch.
            _add(body, "geom", name=f"right_finger_back{i-5}", type="box",
                 pos=(TCP_X - xyz[0] - .0095, y_inner + sign * .002, -xyz[2]),
                 size=(.0075, .0015, .0065), rgba="0 0 0 0" if visual else ".24 .26 .27 1",
                 group=3, friction="1 .001 .00005", condim=4, contype=1, conaffinity=1)
    used = {g.get("mesh") for g in world.iter("geom")}
    for mesh in list(asset):
        if mesh.get("name") not in used:
            asset.remove(mesh)
    root.extend((world, asset, rig.find("actuator")))
    return root


class Arm:
    """An absolute TCP target plus full jaw gap, executed by position servos."""

    def __init__(self, model):
        self.model = model
        self.site = model.site("right_tcp").id
        self.aids = np.array([model.actuator("target/" + n).id for n in CONTROL_NAMES])
        jids = np.array([model.joint(n).id for n in CONTROL_NAMES])
        self.qidx, self.vidx = model.jnt_qposadr[jids], model.jnt_dofadr[jids]
        self.lo, self.hi = model.actuator_ctrlrange[self.aids].T
        self.pad_ids = np.array([model.geom(n).id for n in PAD_NAMES])

    def targets(self, xyz, gap):
        q = np.array((*vertical_ik(xyz), gap / 2, gap / 2))
        if not np.all((q >= self.lo) & (q <= self.hi)):
            raise ValueError(f"AC-One joint or opening limit exceeded: {q}")
        return q

    def reset(self, data, xyz, gap):
        """At episode initialization only, position the arm without touching any object."""
        q = self.targets(xyz, gap)
        data.qpos[self.qidx] = q
        data.qvel[self.vidx] = 0
        data.ctrl[self.aids] = q
        mj.mj_forward(self.model, data)

    def command(self, data, xyz, gap):
        """Set actuator references. The caller advances the full simulation."""
        data.ctrl[self.aids] = self.targets(xyz, gap)

    def tcp(self, data):
        return data.site_xpos[self.site].copy()

    def gap(self, data):
        return float(data.qpos[self.qidx[-2:]].sum())
