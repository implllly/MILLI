"""Seeded, arm-independent tabletop inspections using the product meshes.

All movable objects have free roots. Even the laptop, cabinet and bare
earpiece respond to gravity. Only the ordinary support surface is fixed.
No reward, published example policy or hardware force calibration is implied.
"""

from __future__ import annotations

import json
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from .magsafe import MagSafe3, pin_contact
from .modelkit import UP, I, joined, logtube, rot
from .product_lab import ELEMENT, NAMES, add_contact, frame, kit_for, scene_root, vector
from .product_palette import MATERIALS


def _filemesh(vertices, triangles, normals=None, uv=None):
    """MuJoCo's uncompressed binary mesh format, with positions in metres."""
    ns = np.empty((0, 3)) if normals is None else normals
    st = np.empty((0, 2)) if uv is None else uv
    return (
        struct.pack("<4i", len(vertices), len(ns), len(st), len(triangles))
        + np.asarray(vertices * 0.001, "<f4").tobytes()
        + np.asarray(ns, "<f4").tobytes()
        + np.asarray(st, "<f4").tobytes()
        + np.asarray(triangles, "<i4").tobytes()
    )


def _veneer_texture(assets, files, mat):
    from io import BytesIO

    from PIL import Image

    from .furniture_grain import SCANS

    stem, tint, rough, _ = SCANS[mat]
    name = "board_" + mat
    path = f"shapes/{stem}.png"
    if path not in files:
        # Decode the 2k mip directly from the source JPEG. MJCF uses RGB PNG.
        raw = BytesIO()
        with Image.open(
            Path(__file__).with_name("furniture_assets") / (stem + "_diff_4k.jpg")
        ) as image:
            image.draft("RGB", (2048, 2048))
            image.save(raw, format="PNG", compress_level=1)
        files[path] = raw.getvalue()
        ELEMENT(assets, "texture", name=stem, type="2d", file=path)
    if assets.find(f"material[@name='{name}']") is None:
        colour = vector(np.clip(tint, 0.0, 1.0) ** (1 / 2.2)) + " 1"
        ELEMENT(
            assets,
            "material",
            name=name,
            texture=stem,
            rgba=colour,
            specular=str(0.25 * (1 - rough)),
            shininess=str(0.45 * (1 - rough)),
        )
    return name


def add_visuals(root, kit):
    """Package indexed surfaces. All visual geoms have zero mass and contact masks."""
    from .furniture_grain import SCANS, indexed

    assets = root.find("asset")
    bodies = {x.get("name"): x for x in root.iter("body")}
    files = {}
    batch = {}
    for item in kit.surfaces:
        batch.setdefault((item.body, item.material), []).append(item)
    for n, ((body, mat), items) in enumerate(batch.items()):
        name = f"visual{n}"
        path = "shapes/" + name + ".msh"
        rgb, rough, metal, _ = MATERIALS[mat]
        style = {"rgba": vector(np.array(list(bytes.fromhex(rgb))) / 255.0) + " 1"}
        if mat in SCANS:
            parts = [indexed(s.label, mat, s.vertices, s.faces, s.smooth) for s in items]
            v, f = joined([a[:2] for a in parts])
            ns = np.vstack([a[2] for a in parts])
            uv = np.vstack([a[3] for a in parts])
            files[path] = _filemesh(v, f, ns, uv)
            style = {"material": _veneer_texture(assets, files, mat)}
        else:
            v, f = joined([(s.vertices, s.faces) for s in items])
            files[path] = _filemesh(v, f)
            if kit.product in ("chest", "cabinet") and metal > 0.5:
                matte = "hardware_" + mat
                if assets.find(f"material[@name='{matte}']") is None:
                    ELEMENT(
                        assets,
                        "material",
                        name=matte,
                        rgba=style["rgba"],
                        specular=str(0.7 * metal),
                        shininess=str(1 - rough),
                    )
                style = {"material": matte}
        ELEMENT(assets, "mesh", name=name, file=path, inertia="shell", maxhullvert="32")
        ELEMENT(
            bodies[body],
            "geom",
            type="mesh",
            name=f"visible/{body}/{mat}",
            mesh=name,
            group="2",
            contype="0",
            conaffinity="0",
            mass="0",
            **style,
        )
    if kit.product in ("chest", "cabinet"):
        _light_furniture(root, kit)
    return files


def _light_furniture(root, kit):
    """Real-time viewer lighting, with no additions to the contact space."""
    world = root.find("worldbody")
    cabinet = kit.product == "cabinet"
    visual = ELEMENT(root, "visual")
    ELEMENT(visual, "global", azimuth="23", elevation="-31", offwidth="1280", offheight="960")
    ELEMENT(visual, "quality", shadowsize="2048", offsamples="4")
    ELEMENT(
        visual,
        "headlight",
        ambient=".338 .349 .367",
        diffuse=".21 .197 .179",
        specular=".117 .116 .103",
    )
    ELEMENT(visual, "map", znear=".001", zfar="8", shadowscale="1.02")
    ELEMENT(
        root.find("asset"),
        "texture",
        type="skybox",
        builtin="gradient",
        width="256",
        height="1536",
        rgb1=".51 .582 .6",
        rgb2=".676 .675 .637",
    )
    world.find("geom[@name='desk']").set("rgba", ".723 .698 .651 1")
    main = world.find("light")
    main.attrib.update(
        name="window",
        pos="-.46 .52 .65",
        dir=".55 -.505 -.743",
        diffuse=".486 .43 .37",
        specular=".459 .427 .378",
    )
    ELEMENT(
        world,
        "light",
        name="return",
        pos="-.45 -.51 .38",
        dir=".72 .41 -.35",
        directional="true",
        castshadow="false",
        diffuse=".314 .316 .322",
        specular=".282 .298 .316",
    )
    root.find("statistic").attrib.update(
        center=".052 0 .117" if cabinet else ".039 0 .057", extent=".546" if cabinet else ".395"
    )
    # Fixed review cameras follow the original seeded orientation, not the key.
    basis = world.find("body[@name='cabinet']" if cabinet else "body[@name='lock']")
    rot3 = Rotation.from_quat(np.roll(np.fromstring(basis.get("quat"), sep=" "), -1)).as_matrix()
    origin = np.fromstring(basis.get("pos"), sep=" ")
    for label, eye in [
        ("closed", [-1.0, -0.68, 0.71]),
        ("inside", [-1.0, 0.53, 0.46 if cabinet else 1.04]),
    ]:
        normal = rot3 @ eye
        normal /= np.linalg.norm(normal)
        right = np.cross([0, 0, 1], normal)
        right /= np.linalg.norm(right)
        up = np.cross(normal, right)
        centre = origin + rot3 @ (
            [0.069, -0.121, -0.034]
            if cabinet
            else [0.086, 0, 0.062]
            if label == "inside"
            else [0.07, 0, -0.004]
        )
        ELEMENT(
            world,
            "camera",
            name=label,
            pos=vector(centre + normal * (0.911 if cabinet else 0.682)),
            xyaxes=vector(np.r_[right, up]),
            fovy="40" if label == "inside" else "39",
        )


def placement(kit, key, seed, *, contents=False):
    """Positions in mm and orientations in degrees. No endpoint pose is used."""
    if not isinstance(seed, (int, np.integer)) or not 0 <= seed < 2**32:
        raise ValueError("seed must be uint32")
    if contents and key not in ("cabinet", "chest"):
        raise ValueError("Furniture contents require a cabinet or chest")
    rng = np.random.default_rng(seed)
    u = rng.uniform
    offsets = np.array([u(-29, 31), u(-46, 46), 0.12])
    yaw = rot("z", u(-17.6, 18.65))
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

    if key in NAMES[:4]:
        d = kit.dims
        pc = key in ("x230", "p52")
        y = d["port_from_midline"] * (1 if not pc else -1)
        loc = np.array([-27.0, y * 0.76, d["inlet_height"]])
        free("computer", loc, I, {"p52": 2.45, "x230": 1.475}.get(key, 1.61))
        lead = loc + np.array([u(-149.0, -84.0) if pc else u(-124.0, -54.0), u(-87.0, 85.0), 0.0])
        lead[2] = d["rest_height"] + 0.041
        free("plug", lead, rot("z", u(-61.0, 15.0)), 0.014 if pc else 0.0087)
        from .power_design import cable_path

        points = cable_path(kit)
        knots = np.linspace(0, len(points) - 1, 20, dtype=int)
        radius = d["cord_radius"]
        points = points[knots]
        # The initial slack is authored as a curve. It becomes a chain of
        # freely moving links, and only the first end belongs to the plug.
        for i, (a, b) in enumerate(zip(points, points[1:])):
            name = f"cord{i:02d}"
            p = a if i == 0 else a - points[i - 1]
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
        from .household_case import furnish

        furnish(kit)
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


def _tree(kit, bodies, seed):
    root, asset, world = scene_root(kit.product)
    ELEMENT(root, "statistic", center="0 0 .08", extent=".56")
    ELEMENT(
        world,
        "light",
        pos="-.2 -.32 .8",
        dir=".1 .21 -1",
        directional="true",
        diffuse=".81 .77 .72",
    )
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


def manifest(kit, bodies, m, d):
    return dict(
        model=kit.product,
        root_free=[n for n, s in bodies.items() if "parent" not in s],
        shapes=len(kit.solids),
        surface_triangles=sum(len(s.faces) for s in kit.surfaces),
        geom_count=m.ngeom,
        gravity=m.opt.gravity.tolist(),
        fixed_surfaces=["desk"],
        poses={
            n: [(d.body(n).xpos * 1.0e3).tolist(), d.body(n).xmat.reshape(3, 3).tolist()]
            for n in bodies
        },
    )


def tabletop(model, seed=17, *, seconds=3.00, with_visuals=False, contents=False):
    """Return a gravity-settled state with the same geometry as the fit test."""
    kit = kit_for(model, exchange=True)
    bodies = placement(kit, model, seed, contents=contents)
    tree = _tree(kit, bodies, seed)
    files = add_visuals(tree, kit) if with_visuals else {}
    xml = ET.tostring(tree, encoding="unicode")
    m = mj.MjModel.from_xml_string(xml, assets=files)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    before = manifest(kit, bodies, m, d)
    incident = []
    for hit in d.contact:
        a, b = (m.geom(int(idx)).name for idx in hit.geom)
        if hit.dist < -0.00003:
            incident.append([a, b, float(hit.dist * 1.0e3)])
    peak = 0.0
    steps = round(seconds / m.opt.timestep)
    magnet = MagSafe3(m) if model == "mac-mag" else None
    for _ in range(steps):
        if magnet is None:
            mj.mj_step(m, d)
        else:
            magnet.step(m, d, 1)
        if d.ncon:
            peak = max(peak, float(-d.contact.dist.min() * 1.0e3))
    mj.mj_forward(m, d)
    after = manifest(kit, bodies, m, d)
    ws = {mj.mjtWarning(i).name: int(row.number) for i, row in enumerate(d.warning) if row.number}
    roots = [n for n, v in bodies.items() if "parent" not in v]
    report = dict(
        model=model,
        seed=seed,
        mujoco=mj.__version__,
        profile="product-study-1",
        seconds=float(d.time),
        start=before,
        settled=after,
        initial_overlap=incident,
        peak_overlap_mm=peak,
        warning=ws,
        end_ncon=d.ncon,
        velocity_mm_s={
            n: float(np.linalg.norm(d.joint("free/" + n).qvel[:3]) * 1.0e3) for n in roots
        },
        rotation_rad_s={n: float(np.linalg.norm(d.joint("free/" + n).qvel[3:])) for n in roots},
    )
    if ws or not np.isfinite(d.qpos).all() or abs(d.time - steps * m.opt.timestep) > 1.0e-7:
        raise RuntimeError(f"unstable bench: {model} {seed} {ws} time={d.time}")
    return kit, report, xml, files, d.qpos.copy()


def export_scene(model, folder, seed=17, *, contents=False):
    """Export portable MJCF and unmodified indexed graphics plus contact checks."""
    from .product_lab import registration, sweeps

    folder = Path(folder)
    folder.mkdir(exist_ok=False, parents=True)
    kit, report, xml, assets, qpos = tabletop(model, seed, with_visuals=True, contents=contents)
    path = folder / "table.xml"
    path.write_text(xml, encoding="utf8")
    for file, payload in assets.items():
        p = folder / file
        p.parent.mkdir(exist_ok=True, parents=True)
        p.write_bytes(payload)
    m = mj.MjModel.from_xml_path(str(path.resolve()))
    d = mj.MjData(m)
    d.qpos[:] = qpos
    mj.mj_forward(m, d)
    report["qpos"] = qpos.tolist()
    original = kit_for(model)
    report["registration"] = registration(original)
    report["sweeps"] = [s.run() for s in sweeps(original)]
    (folder / "review.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=1, allow_nan=False) + "\n", encoding="utf8"
    )
    return dict(
        model=model,
        path=str(path),
        report=str(folder / "review.json"),
        warnings=report["warning"],
        valid_path=all(s["valid"] for s in report["sweeps"]),
        seed=seed,
    )
