"""Opt-in household tasks. Keep the published everyday-1 task table frozen."""

from importlib import import_module

SCENES = {
    "life/door-key": ("cabinet", "DoorKey"),
    "life/ear-tip": ("ear_tip", "EarTip"),
    "life/zip-bag": ("zip_bag", "ZipBag"),
    "life/lockbox": ("lockbox", "Lockbox"),
    "life/laptop-usbc": ("laptop_usbc", "LaptopUSB"),
    "life/laptop-power": ("laptop_power", "LaptopPower"),
    "life/keycap": ("keycap", "Keycap"),
    "life/bottle": ("bottle", "Bottle"),
    "life/yellow-leaf": ("yellow_leaf", "YellowLeaf"),
    "life/shirt-button": ("shirt", "Shirt"),
    "life/refill": ("refill", "Refill"),
    "life/change-refill": ("refill", "ChangeRefill"),
    "life/remote": ("remote", "Remote"),
}


def resolve(key):
    module, name = SCENES[key]
    return getattr(import_module("." + module, __package__), name)


def assemble(scene, root):
    """Keep an exact inventory of scene bodies, separate from the robot.

    Only the desk or room floor is fixed. All new subassemblies must
    have free roots. Child joints describe parts of the actual object.
    """
    world = root.find("worldbody")
    before = set(world)
    constraints = set(root.iter("equality"))
    equalities = {child for node in constraints for child in node}
    scene.assemble(root)
    added = [node for node in world if node not in before]
    surfaces = [node for node in added if node.tag == "geom"]
    floor = {"yellow_leaf": "balcony/floor", "door_key": "entry/floor"}.get(
        scene.category, "desk/top"
    )
    if hasattr(scene, "kit"):
        floor = "desk"
    if (
        len(surfaces) != 1
        or surfaces[0].get("name") != floor
        or any(node.tag not in ("geom", "body") for node in added)
    ):
        raise ValueError("household scene requires a single unassisted support surface")
    objects = [node for node in added if node.tag == "body"]
    if not objects:
        raise ValueError("missing household objects")
    for node in objects:
        if node.find("freejoint") is None and node.find("joint[@type='free']") is None:
            raise ValueError("world-mounted prop: " + node.get("name", "?"))
        if node.get("mocap") == "true":
            raise ValueError("mocap props are not allowed")
    scene.object_roots = tuple(node.attrib["name"] for node in objects)
    scene.object_links = tuple(b.attrib["name"] for node in objects for b in node.iter("body"))
    for node in root.iter("equality"):
        for link in set(node) - equalities:
            # The cabinet cylinder drives the sliding bolt. The key is free.
            if (
                scene.category == "cabinet"
                and link.tag == "joint"
                and link.get("name") == "bolt-drive"
                and (link.get("joint1"), link.get("joint2")) == ("joint/bolt", "joint/rotor")
            ):
                continue
            # Internal rod-end pins close the two slider cranks. No constraint
            # touches the key, the door hinge, the robot, or the floor.
            if (
                scene.category == "door_key"
                and link.tag == "connect"
                and (link.get("body1"), link.get("body2"))
                in (("rod-1", "bolt-1"), ("rod1", "bolt1"))
            ):
                continue
            # A leaf can detach at an internal stem joint. No world anchors.
            if (
                scene.category != "yellow_leaf"
                or link.tag not in ("weld", "connect")
                or any(link.get(k) not in scene.object_links for k in ("body1", "body2"))
            ):
                raise ValueError("unexpected fixture in a household scene")


def geometry(model, scene):
    """Extract only the visible parts of the objects, in their own link frames.
    No scores, targets, gripper states or contact flags cross into Cycles.
    """
    if scene.category == "door_key":
        return [{"cabinet": "foster"}]
    if scene.category == "yellow_leaf":
        return [
            {
                "plant": "pothos",
                "side": scene.side,
                "pattern": scene.pattern,
                "colour": int(scene.seed),
            }
        ]
    if scene.category in ("laptop_power", "laptop_usbc"):
        return [{"notebook": scene.model, "lid": scene.opening, "links": len(scene.route)}]
    if scene.category == "lockbox":
        return [{"chest": "drlex200"}]
    if scene.category == "zip_bag":
        return [{"pouch": "single"}]
    if scene.category == "ear_tip":
        return [{"earpiece": "openearable"}]
    if scene.category == "bottle":
        return [{"container": "pet500"}]
    if scene.category == "remote":
        return [{"remote": "ir-aa"}]
    if scene.category == "refill":
        return [{"pen": "triangular", "spent": scene.exchange}]
    if scene.category == "shirt":
        return [{"garment": "simon"}]
    if scene.category != "keycap":
        raise ValueError(f"no geometry for {scene.category}")
    out = []
    for name in scene.object_links:
        body = model.body(name)
        start = int(body.geomadr[0])
        for i in range(start, start + int(body.geomnum[0])):
            g = model.geom(i)
            if g.rgba[3] == 0:
                continue
            out.append(
                dict(
                    frame=name,
                    label=g.name,
                    size=(g.size * 1000).tolist(),
                    pos=(g.pos * 1000).tolist(),
                )
            )
    return out


def focus_points(env):
    """Primary interaction points in metres, derived from the settled layout."""
    import numpy as np

    def p(name, offset=(0.0, 0.0, 0.0)):
        body = env.d.body(name)
        return body.xpos + body.xmat.reshape(3, 3) @ (np.asarray(offset) * 0.001)

    if hasattr(env.scene, "kit"):
        names = [env.scene.part, env.scene.mate]
        if env.scene.key == "jotter-change":
            names.append("spent")
        return [p(n) for n in names]
    kind = env.scene.category
    if kind == "yellow_leaf":
        from .canopy import surfaces

        sheet = surfaces(env.scene.side, env.scene.pattern)[0][2]
        return [p("leaf0/blade", sheet[12, 6]), p("leaf0/stem")]
    if kind == "door_key":
        return [p("key", (0, 32, 0)), p("escutcheon")]
    if kind in ("laptop_power", "laptop_usbc"):
        return [p("lead", (-9.5, 0, 0)), p("notebook")]
    if kind == "lockbox":
        return [p("bow", (0, 34, 0)), p("box", (0, 42, 44))]
    if kind == "zip_bag":
        return [p("seam/0"), p("seam/8"), p("seam/16")]
    if kind == "ear_tip":
        return [p("sleeve", (0, 0, 4)), p("earpiece", (0, 0, 13))]
    if kind == "bottle":
        return [p("cap"), p("bottle")]
    if kind == "remote":
        return [p("aa1"), p("aa2"), p("pack", (0, 0, 9))]
    if kind == "refill":
        return [p("cartridge"), p("barrel", (45, 0, 0))]
    if kind == "shirt":
        return [p("button"), p("facing")]
    if kind == "keycap":
        return [p("keycap", (0, 0, 5)), p("switch")]
    raise KeyError(kind)


def review_candidates(env):
    """Static offline views. The director rates arm occlusion over the trace."""
    import numpy as np

    from .replay import review_pose
    from .roster import yaw

    scene = env.scene
    category = scene.category
    points = np.stack(focus_points(env))
    center = (points.min(0) + points.max(0)) * 0.5
    az, elev = -0.9, 52.0
    span = max(0.16, np.linalg.norm(np.ptp(points, axis=0)) + 0.108)
    focal = 50.0
    if hasattr(scene, "kit"):
        # Look along the front of the assembled part and include the travel
        # of the moving leaf or cartridge. Coordinates in metres.
        normal = env.d.body(scene.mate).xmat.reshape(3, 3)[:, 0]
        az = np.arctan2(-normal[1], -normal[0]) + 0.55
        if scene.part == "key":
            elev = 27.0
            span = max(span, 0.58 if category == "cabinet" else 0.46)
            center[2] += 0.042
        elif scene.part == "plug":
            span, elev = max(span, 0.282), 31.0
        elif scene.part == "cartridge":
            span, elev = max(span, 0.355), 52.0
        else:
            span, elev = max(span, 0.16), 45.0
    elif category == "zip_bag":
        az = scene.angle + np.pi / 2
        center = center + yaw(scene.angle) @ [0.0, -0.030, 0.018]
        span, elev = 0.29, 41.0
    elif category == "yellow_leaf":
        az = np.arctan2(-center[1], -center[0])
        center = 0.65 * center + 0.35 * np.r_[scene.xy * 0.001, 0.137]
        span, elev = 0.463, 37.0
    elif category == "door_key":
        az, elev = scene.angle + np.pi / 2, 25.0
        center[2] += 0.023
        span = max(span, 0.487)
    elif category in ("laptop_power", "laptop_usbc"):
        az, elev = scene.angle + np.pi, 27.0
        center[2] += 0.016
        span = max(span, 0.235)
    elif category == "lockbox":
        az, elev = scene.angle + np.pi / 2, 31.0
        box = env.d.body("box").xpos
        center = 0.78 * box + 0.22 * points[0] + [0.0, 0.0, 0.048]
        raised = [
            box + yaw(scene.angle) @ [s * 0.074, y, z]
            for s in (-1, 1)
            for y, z in ((-0.043, 0.11), (0.046, 0.003))
        ]
        points = np.vstack((points, raised))
        span = max(span, 0.31)
    elif category == "remote":
        # A side view shows the two opposing polarities during insertion.
        az, elev = scene.layout["yaw_rad"][0] - np.pi / 2, 52.0
        center[2] += 0.016
        span = max(span, 0.295)
    elif category == "bottle":
        # View from the open side of the counter, below the wrist sweep.
        # Include the base of the bottle as well as the open neck.
        az, elev = 2.74, 24.0
        base = points[1] - [0.0, 0.0, 0.203]
        center = 0.17 * points[0] + 0.83 * (points[1] - [0.0, 0.0, 0.077])
        points = np.vstack((points, base))
        span = max(0.388, np.linalg.norm(points[0] - base) + 0.109)
        focal = 48.0
    elif category == "refill":
        # Include both loose ends, the whole approach stroke in front
        # of the cone, and room to put the spent cartridge down.
        A, B = map(yaw, scene.layout["yaw_rad"])
        b = env.d.body("barrel").xpos
        r = env.d.body("cartridge").xpos
        envelope = [b + A @ [i, 0.0, 0.0] for i in (-0.091, 0.213)] + [
            r + B @ [i, 0.0, 0.0] for i in (-0.067, 0.073)
        ]
        if scene.exchange:
            side = -0.105 if (r - b) @ A[:, 1] > 0 else 0.105
            envelope.extend(b + A @ [i, side, 0.0] for i in (-0.058, 0.102))
        points = np.stack(envelope)
        center = (points.min(0) + points.max(0)) * 0.5 + [0.0, 0.0, 0.014]
        az, elev = scene.layout["yaw_rad"][0] + np.pi / 2, 56.0
        span = max(span, 0.378)
    elif category == "shirt":
        # Look along the buttonhole between the fingertips. Preserve the
        # two plackets in the wider, initially separated configuration.
        az, elev = scene.yaw + scene.spreads[1] + np.pi / 2, 35.0
        center[2] += 0.003
        span = max(0.101, np.linalg.norm(points[0] - points[1]) + 0.093)
        focal = 77.0
    elif category == "keycap":
        span = max(span, 0.352)
    elif category == "ear_tip":
        # A low side view keeps the inclined outlet visible beside the pads.
        az, elev = scene.heading + 1.92, 17.0
        center = 0.46 * points[0] + 0.54 * points[1] + [0.0, 0.0, 0.003]
        span = max(0.118, np.linalg.norm(points[0] - points[1]) + 0.047)
        focal = 68.0
    for da in (0.0, -0.36, 0.36, -0.73, 0.73, -1.1, 1.1):
        if category in ("shirt", "bottle") and da != 0.0:
            continue
        if category in ("ear_tip", "lockbox") and abs(da) > 0.4:
            continue
        # The Panda mast is present in the rendered room, outside the
        # moving arm ray group. Keep the bottle view clear of its upright.
        for angle in (elev,) if category == "bottle" else (elev, elev + 17.0):
            v = np.deg2rad(angle)
            direction = yaw(az + da) @ [np.cos(v), 0.0, np.sin(v)]
            distance = span * focal / 36.0
            eye = center + distance * direction
            if eye[0] > 0.807:
                continue
            cam = review_pose(eye, center, focal)
            view = (points - eye) @ np.asarray(cam["R"])
            f = min(
                focal,
                np.min(
                    -view[:, 2, None]
                    * np.array([14.6, 9.9])
                    / np.maximum(np.abs(view[:, :2]), 1.0e-8)
                ),
            )
            if f <= 0.0:
                continue
            cam = review_pose(eye, center, f)
            cam["fstop"] = 69.0 if category in ("ear_tip", "shirt") else 24.0
            rays = (
                np.array(
                    [
                        [x * 18.0 / f, y * 13.5 / f, -1.0]
                        for y in (-0.66, -0.33, 0.0, 0.33, 0.66)
                        for x in (-0.8, -0.4, 0.0, 0.4, 0.8)
                    ]
                )
                @ np.asarray(cam["R"]).T
            )
            rays /= np.linalg.norm(rays, axis=1, keepdims=True)
            yield cam, eye, rays.ravel(), distance, 1.0 - f / focal + 0.078 * abs(da)
