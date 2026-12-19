"""Shared finishes, registered robot meshes and daylight studio."""
from artkit import *


def palette():
    paint("nickel", "BFC1BB", .26, .92, grain=.00036, scale=.08, anisotropy=.42)
    paint("chrome", "E0DDD6", .15, 1., grain=.0007, scale=.16)
    paint("bronze", "C89A59", .29, .88, grain=.002, scale=.21)
    paint("darksteel", "464648", .26, .91, grain=.003, scale=.17)
    paint("alloy", "A5A29D", .34, .76, grain=.00065, scale=.13, anisotropy=.38)
    paint("ink", "242322", .44)
    paint("lacquer", "19191C", .29, .34, coat=.35, grain=.003, scale=.18)
    paint("blackout", "090A0D", .51)
    paint("enamel", "E6E4DA", .33, coat=.25)
    paint("ceramic", "F1EEE7", .26, coat=.64, grain=.005, scale=.62)
    paint("red", "C32D18", .26, coat=.4)
    paint("orange", "DE6926", .39, coat=.15)
    paint("abs", "292A2B", .44, grain=.011, scale=.19)
    paint("anodized", "26272A", .34, .72, grain=.003, scale=.22)
    paint("rubber", "181717", .48, grain=.012, scale=.25)
    paint("porcelain", "D3D3CA", .36, .12, grain=.007, scale=.42)
    paint("cast", "34353B", .32, .54, grain=.006, scale=.32)
    paint("jaw", "2B292A", .43, .67, grain=.009, scale=.13)
    paint("oxide", "262629", .42, .44, grain=.008, scale=.24, attribute="Registered")
    paint("glass", "F3F7F9", .036, glass=.98, ior=1.52)
    paint("quartz", "163339", .12, .54, coat=.84)
    paint("velvet", "19191A", .72, sheen=.17, grain=.017, scale=.17)
    paint("strap", "362A24", .58, grain=.036, scale=.33, sheen=.18)
    paint("thread", "C5AB80", .63, sheen=.24)
    paint("room", "D1C9B8", .77, grain=.051, scale=.69)
    paint("walnut", (.54, .41, .37), .42, grain=.043, scale=1050., texture="wood_table_001")
    paint("ash", (1.10, 1.13, 1.10), .43, grain=.036, scale=1350., texture="wood_table_001")
    paint("nappa", "161516", .53, grain=.13, scale=1.08, pebble=True)
    paint("oat", "C0A787", .54, grain=.075, scale=359., texture="leather_white")
    paint("den", "33353C", .58, grain=.048, scale=219., texture="fabric_pattern_07",
          sheen=.16, tint=True)
    paint("paper", "EBE6D8", .62, grain=.013, scale=.185)
    paint("pulp", "BEAD92", .72, grain=.022, scale=.32)


def _hardware_finish(name, rgb):
    # Preserve the model's finish on the separate lens, bezel, shell and support meshes.
    glass = any(token in name for token in ("_lens", "_window", "_bezel"))
    tone = "".join(f"{c:02X}" for c in np.rint(np.clip(rgb, 0, 1)*255).astype(int))
    key = ("optical-" if glass else "housing-")+tone
    if key not in MATS:
        if glass:
            paint(key, tone, .12, .35, coat=.85)
        else:
            paint(key, tone, .38, .31, grain=.006, scale=.38)
    return key


def attach_robot(cfg, folder):
    k = cfg["platform"]
    with np.load(folder/"geometry.npz", allow_pickle=False) as data:
        for g in cfg["geometry"]:
            body = frame(g["link"])
            label = g.get("source", "").lower()
            i = g["code"]
            if "box" in g:
                xyz, half, q = g["box"]
                name = g.get("name", "")
                finish = (_hardware_finish(name, np.asarray(g["rgb"]))
                          if name.endswith("_visual") else "rubber")
                slab(body, finish, np.array(xyz)*1000, np.array(half)*2000,
                     edge=.12, rot=Quaternion(q))
                continue
            v, f = data["v"+i], data["f"+i]
            scan = "c"+i in data
            rgb = np.asarray(g["rgb"])
            bright = rgb.mean()
            if scan:
                key = "oxide"
            elif g.get("name", "").endswith("_visual"):
                key = _hardware_finish(g["name"], rgb)
            elif "finger" in label or label.startswith(("left_link7", "left_link8", "mv_arm")):
                key = "jaw"
            elif k == "ac":
                key = "porcelain" if bright > .5 else "cast"
            elif k == "tianji":
                key = "porcelain" if bright > .4 else "cast"
            elif np.ptp(rgb) > .16:
                key = "robot-"+str(tuple(np.round(rgb, 2)))
                if key not in MATS:
                    paint(key, rgb*.76, .38, .32, grain=.008, scale=.38)
            else:
                key = ("porcelain" if bright > .64 else "alloy" if bright > .47 else
                       "cast" if bright > .2 else "abs")
            ob = mesh(body, key, v, f, smooth=36., name=label, metres=True)
            if scan:
                c = data["c"+i].astype(float)/255.
                a = c[:, 3:]*.85
                tint = np.clip(c[:, :3], .04, .36)
                calibrated = a*((tint+.055)/1.055)**2.4+(1.-a)*np.asarray(RGB[key])
                attr = ob.data.color_attributes.new(name="Registered", type="FLOAT_COLOR", domain="POINT")
                attr.data.foreach_set("color", np.column_stack((calibrated, np.ones(len(v)))).astype("f").ravel())
    # Older frozen Cycles scenes predate named geoms and have no stand meshes.
    if not any("name" in g for g in cfg["geometry"]):
        _legacy_stand(k)


def _legacy_stand(k):
    if k == "dual_piper":
        slab(None, "cast", (6, 0, 216), (30, 34, 430), 3., 1.)
        slab(None, "cast", (17, 0, 456), (24, 90, 31), 4., 1.)
        for sign in (-1, 1):
            slab(None, "cast", (79, 216*sign, 20), (121, 118, 43), 15., 1.8)
    if k == "piper":
        slab(None, "cast", (67, -70, 20), (121, 118, 43), 15., 1.8)
    if k in ("l5", "piper", "panda"):
        slab(None, "cast", (16, 54, 207), (25, 24, 424), 3., 1.)
        slab(None, "cast", (39, 54, 447), (76, 25, 30), 4., 1.)


def area(name, p, target, watts, width, depth, color):
    light = bpy.data.lights.new(name, "AREA")
    light.energy = watts
    light.shape = "RECTANGLE"
    light.size = width*.001
    light.size_y = depth*.001
    light.color = color
    ob = put(bpy.data.objects.new(name, light), None, p)
    ob.rotation_euler = (Vector(target)-Vector(p)).to_track_quat("-Z", "Y").to_euler()
    return ob


def interior(cfg):
    photo = cfg["category"] == "photo"
    desk = cfg["category"] in ("desk", "stapler")
    w = bpy.data.worlds.new("Daylight")
    SCENE.world = w
    w.use_nodes = True
    net = w.node_tree
    hdr = net.nodes.new("ShaderNodeTexEnvironment")
    hdr.image = bpy.data.images.load(str(DIR/"maps"/"studio_small_09_1k.hdr"))
    bg = net.nodes.get("Background")
    net.links.new(hdr.outputs[0], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = .30 if photo else .39
    # Camera faces a short wall of the working nook, without room-scale vistas.
    slab(None, "room", (835, 0, 415), (25, 4000, 2530), edge=1.0)
    slab(None, "room", (0, -892, 370), (2200, 20, 2400))
    if desk:
        paint("maple", (1.07, 1.01, .875), .44, grain=.027, scale=868., texture="plywood")
    wood = "maple" if desk else "walnut" if photo else "ash"
    z = -2.8 if photo else 0.
    if cfg["category"] != "laundry":
        slab(None, wood, (322, 0, z-16), (985, 1530, 32), 19, 2.8)
        slab(None, wood, (785, 0, 28), (41, 1530, 79), 2, 1.4)
    # Broad lateral window, warm wall bounce and a narrow white reflector.
    target = (360, -5, 25)
    side = 1 if photo or not desk else -1
    area("Window", (567, 564*side, 675), target, 16.4 if photo else 13.8,
         439, 630, (.93, .96, 1.))
    area("Diffuser", (90, -274*side, 660), target, 5.4, 531, 171, (1., .88, .71))
    area("Narrow rim", (685, -185*side, 311), target, 4.2 if photo else 2.4,
         390, 70, (1., .895, .74))
    if photo:
        slab(None, "oat", (337, 0, -1.4), (417, 564, 2.8), 17., .71)
        # The stitched line follows the distance to the rounded perimeter.
        for sign in (-1, 1):
            wire(None, "thread", [(337+sign*201, -267, .03), (337+sign*201, 267, .03)], .19)
            wire(None, "thread", [(144, 274*sign, .03), (530, 274*sign, .03)], .19)
