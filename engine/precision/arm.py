"""AC-One assembly for the vertical manipulation benchmark (metres, radians).

The left arm is parked. The right arm retains its URDF mass tensors, six
driven revolutes and two driven slides. Only pad and finger geometry couples
to the task. The arm links are unmodified visual meshes. Consequently this
workcell is for local unobstructed motions, not obstacle avoidance.
"""

from model_paths import model_path
from math import acos, atan2, cos, hypot, pi, sin, sqrt
import os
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
# Adapted for the light precision grasp. Gains are simulation parameters,
# not measurements of the factory controller or instructions for hardware.
KP = (1100., 1400., 950., 340., 200., 110., 1600., 1600.)
KV = (24., 29., 19., 5.5, 4., 2.4, 16., 16.)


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


def _section(root, tag):
    node = root.find(tag)
    return _add(root, tag) if node is None else node


def add_arm(root, *, visual=False, assets=None):
    """Attach the AC-One to a MuJoCo XML root. Table top z=0. Return root.

    Use visual=False for training to skip mesh compilation. Dynamics are
    identical in both modes. "assets" is the directory containing acone.urdf.
    """
    directory = Path(assets or os.environ.get("ACONE_ASSETS", ASSETS)).resolve()
    urdf = ET.parse(directory / "acone.urdf")
    sdk = ET.parse(directory / "X5-2025-sdk.urdf")
    if root.find("compiler") is None:
        _add(root, "compiler", angle="radian")
    if root.find("compiler").get("angle", "degree") != "radian":
        raise ValueError("Set compiler angle='radian' for the AC-One model")
    world, asset, act = (_section(root, k) for k in ("worldbody", "asset", "actuator"))

    def attach(body, name, color=".105 .12 .14 1"):
        if visual:
            _add(asset, "mesh", name=name, file=model_path(directory / "meshes" / (name + ".STL")))
            _add(body, "geom", type="mesh", mesh=name, rgba=color,
                 contype=0, conaffinity=0, group=2, mass=0)

    base = _add(world, "body", name="base_link", pos=(0, 0, BASE_Z))
    attach(base, "base_white", ".78 .76 .72 1")
    attach(base, "base_black")
    bodies = {"base_link": base}
    parked = (*vertical_ik((.285, -.25, .13)), .018, .018)
    for j in urdf.findall("joint"):
        name = j.find("child").get("link")
        parent = bodies[j.find("parent").get("link")]
        left = name.startswith("left_")
        i = int(name.split("link")[1]) % 10 - 1
        slide = i >= 6
        xyz = np.fromstring(j.find("origin").get("xyz"), sep=" ")
        axis = np.fromstring(j.find("axis").get("xyz"), sep=" ")
        if np.any(np.fromstring(j.find("origin").get("rpy"), sep=" ")):
            raise ValueError("This IK requires the AC-One zero-RPY joint origins")
        quat = np.array([1., 0., 0., 0.])
        if left:
            if slide:
                xyz += parked[i] * axis
            else:
                quat = (cos(parked[i] / 2), *(sin(parked[i] / 2) * axis))
        body = _add(parent, "body", name=name, pos=xyz, quat=quat, gravcomp=int(not left))
        bodies[name] = body
        attach(body, name, ".82 .83 .82 1" if i == 2 else ".105 .12 .14 1")
        if left:
            continue
        inertia = urdf.find(f"link[@name='{name}']/inertial")
        tensor = inertia.find("inertia")
        _add(body, "inertial", pos=inertia.find("origin").get("xyz"),
             mass=inertia.find("mass").get("value"),
             fullinertia=[tensor.get(k) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")])
        limits = j.find("limit")
        lo, hi, force = [float(limits.get(k)) for k in ("lower", "upper", "effort")]
        if not slide:
            sdk_lim = sdk.find(f"joint[@name='joint{i+1}']/limit")
            lo = max(lo, float(sdk_lim.get("lower")))
            hi = min(hi, float(sdk_lim.get("upper")))
        ctrl = CONTROL_NAMES[i]
        _add(body, "joint", name=ctrl, type="slide" if slide else "hinge",
             axis=axis, limited="true", range=(lo, hi), damping=2 if slide else .3,
             armature=.002 if slide else .012)
        _add(act, "position", name=ctrl, joint=ctrl, kp=KP[i], kv=KV[i],
             ctrllimited="true", ctrlrange=(lo, hi), forcelimited="true",
             forcerange=(-force, force))
        if i == 5:
            _add(body, "site", name="right_tcp", pos=(TCP_X, TCP_Y, 0),
                 size=.0003, rgba="0 0 0 0")
        if slide:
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
    return root


class Arm:
    """An absolute TCP target plus full jaw gap, executed by position servos."""

    def __init__(self, model):
        self.model = model
        self.site = model.site("right_tcp").id
        self.aids = np.array([model.actuator(n).id for n in CONTROL_NAMES])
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
