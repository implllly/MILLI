"""Mechanical review for the eight product studies, independent of any arm.

The fixture-free tabletop and the pose sweep share this collision builder.
Only the pose sweep calls mj_forward with prescribed transforms. It measures
geometric interference in mm and is never used as a controller or task score.
"""

import xml.etree.ElementTree as ET
from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .modelkit import rot

NAMES = ("mac-mag", "mac-usb", "p52", "x230", "jotter", "cabinet", "chest", "pods")
ELEMENT = ET.SubElement


def kit_for(model, *, exchange=False, cable=False):
    if model in NAMES[:4]:
        from .power_design import make

        return make(model, with_cable=cable)
    if model == "jotter":
        from .jotter_design import make

        return make(exchange)
    if model in ("cabinet", "chest"):
        from .furniture_key import make

        return make(model)
    if model == "pods":
        from .earbud_design import make

        return make()
    raise KeyError(model)


def vector(x):
    return " ".join(f"{a:.11g}" for a in np.ravel(x))


def quat(R):
    return np.roll(Rotation.from_matrix(R).as_quat(), 1)


def frame(p, R):
    return dict(pos=vector(np.asarray(p) * 0.001), quat=vector(quat(R)))


def add_contact(asset, node, solid, index, *, bearing=1, mask=1, visible=False):
    label = f"c{index}/{solid.body}/{solid.label}"
    shape = solid.kind
    R = solid.R
    if shape == "mesh":
        name = f"convex{index}"
        points = np.unique(solid.size.round(10), axis=0)
        ELEMENT(
            asset,
            "mesh",
            name=name,
            vertex=vector(points),
            scale=".001 .001 .001",
            inertia="convex",
        )
        props = dict(mesh=name)
    elif shape == "cylinder":
        R = solid.R @ rot("y", 90)
        props = dict(size=vector(solid.size * [0.001, 0.0005]))
    elif shape == "box":
        props = dict(size=vector(solid.size * 0.0005))
    else:
        raise ValueError(shape)
    return ELEMENT(
        node,
        "geom",
        type=shape,
        name=label,
        **props,
        **frame(solid.p, R),
        mass="0",
        friction=f"{solid.mu} .000015 .000002",
        group="3",
        rgba=".88 .52 .11 1" if visible else ".88 .52 .11 0",
        contype=str(bearing),
        conaffinity=str(mask),
    )


def scene_root(name):
    root = ET.Element("mujoco", model=f"MILLI-{name}")
    ELEMENT(
        root,
        "compiler",
        angle="radian",
        inertiafromgeom="false",
        autolimits="true",
        fusestatic="false",
        usethread="false",
    )
    ELEMENT(
        root,
        "option",
        timestep=".0005",
        integrator="implicitfast",
        cone="elliptic",
        iterations="60",
        ccd_iterations="120",
        ccd_tolerance="1e-10",
        gravity="0 0 -9.81",
    )
    ELEMENT(
        ELEMENT(root, "default"), "geom", condim="4", solref=".0016 1", solimp=".95 .999 .00006"
    )
    return root, ELEMENT(root, "asset"), ELEMENT(root, "worldbody")


class Gauge:
    """Collision-only workpiece/part cross test with no artificially widened margins."""

    def __init__(self, kit, fixed, free):
        self.kit = kit
        self.fixed = fixed
        self.free = free
        root, assets, world = scene_root(kit.product)
        nodes = {}
        for name in [*fixed, *free]:
            obj = ELEMENT(world, "body", name=name)
            ELEMENT(obj, "freejoint")
            ELEMENT(obj, "inertial", mass=".01", pos="0 0 0", diaginertia="1e-5 1e-5 1e-5")
            nodes[name] = obj
        for i, solid in enumerate(kit.solids):
            if solid.body not in nodes:
                continue
            target = solid.body in fixed
            add_contact(
                assets,
                nodes[solid.body],
                solid,
                i,
                bearing=1 if target else 2,
                mask=2 if target else 1,
                visible=True,
            )
        self.model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        self.data = mj.MjData(self.model)
        self.ptr = {name: self.model.jnt_qposadr[self.model.body(name).jntadr[0]] for name in nodes}
        self.labels = [self.model.geom(i).name for i in range(self.model.ngeom)]

    def at(self, pos, angle=0.0, spread=0.0):
        m, d = self.model, self.data
        for body in self.fixed:
            ptr = self.ptr[body]
            d.qpos[ptr : ptr + 3] = np.asarray(self.fixed[body]) * 0.001
            d.qpos[ptr + 3 : ptr + 7] = [1, 0, 0, 0]
        R = rot("x", angle)
        for body in self.free:
            ptr = self.ptr[body]
            off = {"tab_A": spread, "tab_B": -spread}.get(body, 0.0)
            d.qpos[ptr : ptr + 3] = (np.asarray(pos) + R @ [0.0, 0.0, off]) * 0.001
            d.qpos[ptr + 3 : ptr + 7] = quat(R)
        mj.mj_fwdPosition(m, d)
        n = d.ncon
        if not n:
            return (0.0, None)
        index = int(np.argmin(d.contact.dist))
        pair = d.contact.geom[index]
        return (float(max(0.0, -d.contact.dist[index] * 1000.0)), [self.labels[g] for g in pair])


@dataclass
class Sweep:
    kit: object
    title: str
    fixed: dict
    free: tuple
    start: float
    end: float
    wrong: tuple

    def run(self, count=73):
        gauge = Gauge(self.kit, self.fixed, self.free)
        phases = self.title == "threads"
        elastic = self.title == "snap"

        def phase(x):
            return (x - self.end) * 360.0 / self.kit.dims["pitch"] if phases else 0.0

        def evaluate(x):
            a = phase(x)
            depth, pair = gauge.at([x, 0, 0], a)
            closed = depth
            spread = 0.0
            if elastic:
                spread = float(np.interp(x, *self.kit.dims["tab_path_mm"]))
                if spread > self.kit.dims["tooth_radial_limit"]:
                    raise ValueError("Inspection would exceed tab travel")
                depth, pair = gauge.at([x, 0, 0], a, spread)
            return dict(
                x_mm=float(x),
                overlap_mm=depth,
                angle=float(a),
                interference=pair,
                rest_overlap_mm=closed,
                spread_mm=spread,
            )

        samples = np.linspace(self.start, self.end, count)
        if elastic:
            samples = np.unique(np.r_[samples, np.linspace(0.0, 1.391, count)])[::-1]
        out = [evaluate(x) for x in samples]
        worst = max(out, key=lambda r: r["overlap_mm"])
        cases = []
        for dx, y, z, a in self.wrong:
            x = self.end + dx
            depth, pair = gauge.at([x, y, z], phase(x) + a)
            cases.append(dict(dx_mm=dx, y_mm=y, z_mm=z, roll_deg=a, overlap_mm=depth, pair=pair))
        return dict(
            stage=self.title,
            units="mm",
            samples=out,
            peak=worst,
            end=out[-1],
            negative=cases,
            max_spread_mm=max(q["spread_mm"] for q in out),
            max_rigid_overlap_mm=max(q["rest_overlap_mm"] for q in out),
            valid=bool(worst["overlap_mm"] < 0.005 and min(r["overlap_mm"] for r in cases) > 0.015),
        )


def sweeps(kit):
    n = kit.product
    origin = (0, 0, 0)
    if n in NAMES[:4]:
        y, z = {
            "mac-mag": (0.67, 0.38),
            "mac-usb": (0.4, 0.21),
            "p52": (0.49, 0.417),
            "x230": (0.49, 0.49),
        }[n]
        return [
            Sweep(
                kit,
                "plug",
                {"computer": origin},
                ("plug",),
                -1.0,
                kit.dims["usable_depth"],
                ((0, y, 0, 0), (0, 0, z, 0), (0.66, 0, 0, 0)),
            )
        ]
    if n in ("cabinet", "chest"):
        return [
            Sweep(
                kit,
                "key",
                {"rotor": origin, "lock": origin},
                ("key",),
                -1.0,
                kit.dims["shoulder"] - 0.07,
                ((0, 0.62, 0, 0), (0, 0, 0.413, 0), (0, 0, 0, 11.0)),
            )
        ]
    if n == "jotter":
        return [
            Sweep(
                kit,
                "cartridge",
                {"barrel": origin, "spring": [5.2, 0, 0]},
                ("cartridge",),
                80.0,
                0.02,
                ((0, 0.312, 0, 0), (0, 0, 0.312, 0)),
            ),
            Sweep(
                kit,
                "threads",
                {"barrel": origin},
                ("button_half",),
                77.1,
                72.0,
                ((0, 0, 0, 176.0), (0, 0.281, 0, 0)),
            ),
        ]
    if n == "pods":
        return [
            Sweep(
                kit,
                "snap",
                {"bud": origin},
                ("tip", "tab_A", "tab_B"),
                2.77,
                0.0,
                ((0, 0.46, 0, 0), (0, 0, 0.393, 0), (0, 0, 0, 90.0)),
            )
        ]
    raise KeyError(n)


def registration(kit):
    """Report outliers instead of assuming solver solids align with their meshes.

    A region can be represented by several convex components. Require every
    component's bounds to touch its own region and report its protrusion. Also
    report any shortfall in the enclosing region, e.g. a missing USB shell.
    """
    boxes = {}
    for s in kit.surfaces:
        lo, hi = s.vertices.min(axis=0), s.vertices.max(axis=0)
        for key in [(s.body, s.zone), (s.body, "*")]:
            a, b = boxes.get(key, (lo, hi))
            boxes[key] = (np.minimum(lo, a), np.maximum(hi, b))
    contact = {}
    detached = []
    for c in kit.solids:
        key = c.body, c.zone
        if key not in boxes:
            key = (c.body, "*")
        lo, hi = boxes[key]
        if c.kind == "mesh":
            v = c.size @ c.R.T + c.p
        else:
            v = c.render()[0]
        a, b = v.min(0), v.max(0)
        gap = np.maximum(lo - b, a - hi)
        if gap.max() > 0.025:
            detached.append((c.body, c.label, float(gap.max())))
        u, v = contact.get(key, (a, b))
        contact[key] = (np.minimum(a, u), np.maximum(b, v))
    regions = {}
    for key, (a, b) in contact.items():
        lo, hi = boxes[key]
        regions[":".join(key)] = dict(
            surface_mm=np.array([lo, hi]).tolist(),
            contact_mm=np.array([a, b]).tolist(),
            outside_mm=float(max(0.0, np.max([lo - a, b - hi]))),
            inside_mm=float(max(0.0, np.max([a - lo, hi - b]))),
        )
    return dict(detached=detached, regions=regions)
