"""Mechanical drawings, layout sampling and inertial geometry for product tasks.

Geometry is authored in millimetres. Only compiled MJCF uses SI units.
"""

import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from shapely import LineString

from .magsafe import pin_contact
from .modelkit import UP, I, logtube, rot
from .mounts import TABLE_MOUNTS, clear_hands, clear_lead

CONNECTORS = ("mac-mag", "mac-usb", "p52", "x230")
ELEMENT = ET.SubElement


def kit_for(model, *, exchange=False):
    if model in CONNECTORS:
        from .power_design import make

        return make(model)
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


CONTACT_RGB = {
    "key": ".75 .62 .37",
    "plug": ".32 .32 .31",
    "computer": ".38 .39 .40",
    "cartridge": ".19 .36 .56",
    "spent": ".60 .55 .44",
    "barrel": ".76 .75 .69",
    "cabinet": ".64 .45 .28",
    "lock": ".43 .24 .14",
    "lid": ".45 .26 .15",
    "rotor": ".70 .65 .58",
    "tip": ".96 .94 .89",
    "bud": ".80 .82 .81",
}


def add_contact(asset, node, solid, index, *, bearing=1, mask=1):
    # The optional MuJoCo viewer displays the contact geometry. The policy
    # cameras and Cycles exports use the independently tessellated surfaces.
    color = (
        ".12 .11 .10"
        if solid.body.startswith("cord")
        else CONTACT_RGB.get(solid.body, ".64 .61 .56")
    )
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
        rgba=color + " 1",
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


def placement(kit, key, seed, shift_x, *, shift_y=0.0, contents=False):
    """Positions in mm and orientations in degrees. No endpoint pose is used."""
    if not isinstance(seed, (int, np.integer)) or not 0 <= seed < 2**32:
        raise ValueError("seed must be uint32")
    if contents and key not in ("cabinet", "chest"):
        raise ValueError("Furniture contents require a cabinet or chest")
    if key in ("cabinet", "chest"):
        from .household_case import furnish

        furnish(kit)
    if key == "cabinet":
        top = next(s for s in kit.solids if s.body == "cabinet" and s.label == "top")
        origin = np.array([-32.0, kit.dims["lock_offset"], kit.dims["lock_height"]])
        centre = top.p + origin
        # At wrist height the cabinet sides extend past the closed door.
        stiles = [
            s
            for s in kit.solids
            if (s.body == "lock" and "stile" in s.label) or s.label in ("outer stile", "hinge side")
        ]
        corners = np.array(
            [s.p + origin + sign * (abs(s.R) @ s.size) * 0.5 for s in stiles for sign in (-1, 1)]
        )
        panel = (corners.min(axis=0) + corners.max(axis=0)) * 0.5
        panel_size = np.ptp(corners, axis=0)
        panel_rotation = I
    elif key in CONNECTORS:
        from .power_design import cable_path

        d = kit.dims
        pc = key in ("x230", "p52")
        y = d["port_from_midline"] * (1 if not pc else -1)
        loc = np.array([-27.0, y * 0.76, d["inlet_height"]])
        lid = next(s for s in kit.solids if s.body == "computer" and s.label == "lid")
        panel, panel_size, panel_rotation = loc + lid.p, lid.size, lid.R
        points = cable_path(kit)
        points = points[np.linspace(0, len(points) - 1, 20, dtype=int)]
        radius = d["cord_radius"]
    rng = np.random.default_rng(seed)
    u = rng.uniform
    for _ in range(512):
        offsets = np.array([u(-29, 31), u(-46, 46), 0.12])
        yaw = rot("z", u(-17.6, 18.65))
        position = offsets + [shift_x, shift_y, 0]
        if key == "cabinet":
            near_x = position[0] + yaw[0] @ centre - 0.5 * (abs(yaw[0] @ top.R) @ top.size)
            if near_x < 416.0:
                continue
        elif key in CONNECTORS:
            lead = loc + np.array(
                [u(-149.0, -84.0) if pc else u(-124.0, -54.0), u(-87.0, 85.0), 0.0]
            )
            lead[2] = d["rest_height"] + 0.041
            plug = rot("z", u(-61.0, 15.0))
            # Test the whole sampled cable, including each jacket's radius.
            path = (lead + points @ plug.T) @ yaw.T
            if LineString(position[:2] + path[:, :2]).distance(TABLE_MOUNTS) <= radius:
                continue
            routed = clear_lead(points, yaw @ plug, position + yaw @ lead, radius)
            if routed is None:
                continue
        else:
            break
        if clear_hands(position + yaw @ panel, yaw @ panel_rotation, panel_size):
            break
    else:
        raise ValueError(f"Could not place {key} clear of the robots at home")
    bodies = {}

    def free(name, p, R, mass):
        bodies[name] = dict(p=offsets + yaw @ p, R=yaw @ R, mass=mass)

    def child(name, parent, mass, joint, p=(0.0, 0.0, 0.0)):
        bodies[name] = dict(parent=parent, joint=joint, p=np.asarray(p), R=I, mass=mass)

    def turntable(name, parent, mass, axis, p, limit=1.63, damping=0.006):
        child(
            name,
            parent,
            mass,
            dict(
                type="hinge",
                axis=vector(axis),
                pos=vector(np.asarray(p) * 0.001),
                range=vector([-0.0001, limit]),
                damping=str(damping),
                frictionloss=".0014",
            ),
        )

    if key in CONNECTORS:
        free("computer", loc, I, {"p52": 2.45, "x230": 1.475}.get(key, 1.61))
        free("plug", lead, plug, 0.014 if pc else 0.0087)
        # The initial slack is authored as a curve. It becomes a chain of
        # freely moving links, and only the first end belongs to the plug.
        for i, (a, b) in enumerate(zip(routed, routed[1:])):
            name = f"cord{i:02d}"
            p = a if i == 0 else a - routed[i - 1]
            length = np.linalg.norm(b - a)
            j = dict(
                type="ball",
                damping=".000016",
                stiffness=".00027",
                armature=".000000024",
                range="0 1.08",
                frictionloss=".0000004",
            )
            child(name, "plug" if not i else f"cord{i - 1:02d}", length * 0.000022, j, p)
            bodies[name]["delta"] = b - a
            R = Rotation.align_vectors([b - a], [[1.0, 0.0, 0.0]])[0].as_matrix()
            kit.cylinder(name, "jacket", (b - a) * 0.5, radius, length, R, "lead", mu=0.63)
            kit.part(
                name,
                "flexible lead",
                "black_tpe" if pc else "woven",
                logtube([np.zeros(3), b - a], radius, 16),
                zone="lead",
            )
    elif key == "jotter":
        seed_angle = u(-22, 12)
        axis = rot("z", seed_angle)
        origin = np.array([-68.0, 3.0, 5.066])
        free("barrel", origin, axis, 0.0051)
        free("spent", origin + axis @ [0.33, 0.0, 0.0], axis, 0.0043)
        child("spring", "barrel", 0.000119, None, (5.2, 0, 0))
        free("button_half", [u(20, 50), u(39, 59), 5.067], rot("z", u(-23, 47)), 0.00693)
        free("cartridge", [u(-62.0, -29), u(-78.0, -53.0), 3.084], rot("z", u(-22, 12)), 0.00448)
        for s in kit.surfaces:
            if s.body == "spent" and s.material == "blue_ink":
                s.material = "nickel"
    elif key in ("cabinet", "chest"):
        from . import keeper

        d = kit.dims
        cab = key == "cabinet"
        loc = [-32.0, d["lock_offset"], d["lock_height"]]
        if cab:
            free("cabinet", loc, I, 8.2)
            turntable("lock", "cabinet", 0.92, [0, 0, 1], d["hinge_at"], 1.41, 0.036)
        else:
            free("lock", loc, I, 1.382)
            turntable("lid", "lock", 0.229, [0, 1, 0], d["hinge_at"], 1.702, 0.023)
        turntable("rotor", "lock", 0.0268, [1, 0, 0], [0, 0, 0], keeper.THROW_RAD, 0.000073)
        if cab:
            child(
                "bolt",
                "lock",
                0.0098,
                dict(
                    type="slide",
                    axis="0 1 0",
                    range=vector([-keeper.TRAVEL * 0.001, 0]),
                    damping=".16",
                    armature=".00034",
                ),
            )
        # Dry rotational resistance represents a seated cylinder. This is an
        # engineering estimate, not a key-code test or calibrated torque.
        bodies["rotor"]["joint"].update(
            frictionloss=".032",
            damping=".0016",
            solreffriction=".002 1",
            solimpfriction=".997 .999 .00001",
        )
        free(
            "key",
            [u(-182.0, -109.0), loc[1] + u(-106.0, 96.0), 1.185 if cab else 1.284],
            rot("z", u(-137, 147)) @ rot("x", 180 if rng.random() < 0.364 else 0.0),
            0.00716 if cab else 0.0102,
        )
        if contents:
            from .furniture_contents import stock

            stock(kit, free, loc, rng)
    else:
        # Choose a broad supporting face of the same collision hull that
        # participates in the simulation. It may roll further after release.
        points = np.vstack(
            [a.size + a.p for a in kit.solids if a.body == "bud" and a.zone == "housing"]
        )
        hull = ConvexHull(points)
        n = hull.equations[:, :3]
        score = np.linalg.norm(
            np.cross(
                points[hull.simplices[:, 1]] - points[hull.simplices[:, 0]],
                points[hull.simplices[:, 2]] - points[hull.simplices[:, 0]],
            ),
            axis=1,
        )
        score *= np.clip(-n[:, 0], 0.0, 1.0) ** 2
        normal = n[np.argmax(score)]
        R = (
            rot("z", u(-157, 160))
            @ Rotation.align_vectors([[0.0, 0.0, -1.0]], [normal])[0].as_matrix()
        )
        z = -np.min((points @ R.T)[:, 2]) + 0.04
        free("bud", [u(8, 14), u(-7, 7), z], R, 0.00497)
        R = rot("z", u(-164, 178)) @ (UP if rng.random() < 0.444 else rot("x", 180) @ UP)
        z = -min(float((s.vertices @ R.T)[:, 2].min()) for s in kit.surfaces if s.body == "tip")
        free("tip", [u(-31.0, -23.0), u(-12.0, 12.0), z + 0.031], R, 0.000288)
        for name, sign in [("tab_A", 1), ("tab_B", -1)]:
            child(
                name,
                "tip",
                0.000014,
                dict(
                    type="slide",
                    axis=f"0 0 {sign}",
                    range="0 .000329",
                    damping=".029",
                    stiffness="21",
                    armature=".000023",
                    solreflimit=".0018 1",
                ),
            )
    return bodies


def drawing(kit, bodies):
    root, asset, world = scene_root(kit.product)
    ELEMENT(
        world,
        "geom",
        name="desk",
        type="box",
        size=".748 .635 .017",
        pos="0 0 -.017",
        rgba=".54 .42 .336 1",
        condim="6",
        friction=".72 .000052 .000028",
        conaffinity="5",
        contype="1",
    )
    nodes = {}
    for name, row in bodies.items():
        obj = ELEMENT(
            nodes[row["parent"]] if "parent" in row else world,
            "body",
            name=name,
            **frame(row["p"], row["R"]),
        )
        if "parent" not in row:
            ELEMENT(obj, "freejoint", name="free/" + name)
        elif row["joint"]:
            ELEMENT(obj, "joint", name="joint/" + name, **row["joint"])
        vs = [s.vertices for s in kit.surfaces if s.body == name]
        v = np.vstack(vs)
        mass = row["mass"]
        size = (np.ptp(v, axis=0) * 0.001) ** 2
        c = (np.min(v, axis=0) + np.max(v, axis=0)) * 0.5
        if name == "bud":
            c = np.array([-8.24, 0.0, 1.87])
        if name == "computer":
            c = np.array(kit.dims["origin"])
            c[2] = kit.dims["deck_height"] + 4.0
        if name == "lock" and kit.product == "cabinet":
            c[0] = 10.48
        inertia = mass * (np.sum(size) - size) / 12.0
        ELEMENT(
            obj,
            "inertial",
            mass=str(mass),
            pos=vector(c * 0.001),
            diaginertia=vector(np.maximum(inertia, 2.0e-11)),
        )
        nodes[name] = obj
    for i, solid in enumerate(kit.solids):
        line = solid.body.startswith("cord")
        collider = add_contact(
            asset, nodes[solid.body], solid, i, bearing=4 if line else 1, mask=1 if line else 5
        )
        if kit.product == "mac-mag":
            pin_contact(collider, solid)
        if solid.zone in ("stop", "strike"):
            # The stop and keeper are hard metal edges rather than the
            # silicone, wood and cable materials elsewhere on this bench.
            # Retain a small compliance floor (no rigid joint or hook weld).
            collider.set("solref", ".00064 1")
            collider.set("solimp", ".998 .999 .00001")
    if kit.product == "cabinet":
        from . import keeper

        # One internal transmission links rotor motion to bolt travel.
        # Neither moving part is linked to the key or the outside world.
        eq = ELEMENT(root, "equality")
        ELEMENT(
            eq,
            "joint",
            name="bolt-drive",
            joint1="joint/bolt",
            joint2="joint/rotor",
            polycoef=vector([0.0, -keeper.TRAVEL * 0.001 / keeper.THROW_RAD, 0.0, 0.0, 0.0]),
            solref=".002 1",
            solimp=".99 .999 .00001",
        )
    return root
