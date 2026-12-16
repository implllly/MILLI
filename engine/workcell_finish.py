"""Cycles-only finishes for the precision workcells (Blender units are mm).

The renderer calls enhance once, after assembly and before processing poses.
Nothing here depends on the observed image, trial identity or robot state.
"""
from pathlib import Path


# Key position, key dimensions, flux in the worker's mm scale, side of the
# reflected strip, and the fraction of the cell's dedicated inspection lamps.
# All positions are in the workshop frame. Moving the workpiece never moves a lamp.
_LIGHTS = {
    "assembly": ((182, -325, 549), (484, 235), 4.65e6, 1, .46),
    "electrical": ((352, 344, 523), (510, 166), 4.10e6, -1, .58),
    "machine": ((200, 272, 516), (413, 178), 3.65e6, -1, .78),
    "inspection": ((251, -249, 528), (390, 164), 2.78e6, 1, .62),
}
_FAMILY = {
    "rail": "electrical", "terminal": "electrical", "wirepath": "electrical",
    "spindle": "machine", "gland": "machine", "m3": "machine",
    "optics": "inspection", "datumplate": "inspection", "microstage": "inspection",
}


def _light_room(g, family):
    b, scene, light = g["b"], g["s"], g["light"]
    cfg = g["cfg"]
    p, size, watts, side, local = _LIGHTS[family]
    gain = cfg["light"]
    warm = cfg["warm"]
    # Keep grazing highlights on ports, optical seats and spindle lands.
    # The two artificial panels directly in front of the splash guard
    # otherwise throw a conspicuous triangular reflection on every cell.
    factor = {"Window": .08, "Bench": .12, "Panel": 0., "Wall": 0.,
              "Wall wash": .16, "Work light": .38,
              "ESD lamp": .31, "Side lamp": .25, "Cool strip": .32}
    for lamp in b.data.lights:
        lamp.energy *= factor.get(lamp.name, local)

    bg = scene.world.node_tree.nodes["Background"]
    net = scene.world.node_tree
    env = net.nodes.new("ShaderNodeTexEnvironment")
    hdr = Path(__file__).resolve().parent/"milli_living"/"maps"/"studio_small_09_1k.hdr"
    env.image = b.data.images.load(str(hdr), check_existing=True)
    # High-frequency structure in reflections, low ambient diffuse illumination.
    net.links.new(env.outputs["Color"], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = .41 * gain

    light("Overhead LED bank", p, (372, 0, 12), watts*gain, *size,
          (.905 + warm, .966, 1. - warm))
    light("Return from side wall", (143, side*509, 313), (390, 0, 96),
          1.19e6*gain, 451, 342, (1., .901, .784))
    light("Shelf tube", (619, 34, 413), (364, -17, 11),
          368000*gain, 614, 34, (.836, .921, 1.))
    # Gentle spill across the rear panel; no direct lamp aimed into the lens.
    light("Ceiling return", (529, -side*311, 644), (753, 72, 183),
          519000*gain, 290, 420, (1., .965, .911))


def _family(mat, bs):
    """Use the builder's stock names and metallicity. Preserve glass and print."""
    name = mat.name.lower()
    def tagged(*tokens):
        return any(word in name for word in tokens)
    if tagged("glass", "legend", "etch", "print", "engraving", "aperture", "bore darkness"):
        return
    emissive = bs.inputs["Emission Color"]
    if bs.inputs["Transmission Weight"].default_value or emissive.is_linked or any(emissive.default_value[:3]):
        return
    if tagged("ac calibration", "ac-one black oxide", "gripper", "jaw"):
        return "gripper"
    if tagged("bearing ball", "lapped bearing", "ground shaft", "helical grind", "slide way"):
        return "ground"
    if tagged("worktop", "desktop", "bench", "dissipative vinyl", "esd surface",
              "antistatic rubber", "grounded elastomer", "anti slip nitrile", "gray urethane",
              "dissipative rubber", "dissipative liner"):
        return "mat"
    if tagged("rear enamel", "powder", "emc enamel", "warm white", "rear barrier",
              "extrusion", "blue steel louvre", "envelope"):
        return "panel"
    if tagged("soldermask", "covered trace", "solder mask"):
        return "pcb"
    if tagged("elastomer", "polyurethane", "epdm", "jacket", "nylon", "mould", "pvc",
              "polycarbonate", "silicone", "insulator", "nitrile", "pa6"):
        return "polymer"
    if tagged(" | ", "anodis", "anodiz", "casting", "phosphat", "grit blast"):
        return "housing"
    if not bs.inputs["Metallic"].is_linked and bs.inputs["Metallic"].default_value > .72:
        return "machined"


# Long-range patch size in mm, peak-to-peak roughness shift, relief depth
# in mm, grain spacing and directional scale. Existing texture layers remain.
_FINISH = {
    "gripper": (8., .19, .006, .41, (.13, 1., .8)),
    "ground": (5., .071, .0008, .084, (1., 1., 1.)),
    "mat": (78., .238, .032, 1.2, (.92, 1., .9)),
    "panel": (83., .155, .015, .73, (1., 1., 1.)),
    "pcb": (4., .09, .0018, .35, (1., 1., 1.)),
    "polymer": (7., .12, .005, .34, (1., .88, 1.)),
    "housing": (21., .15, .008, .52, (1., 1., .76)),
    "machined": (12., .132, .0023, .24, (.047, 1., .91)),
}


def _finish(mat, bs, family):
    net = mat.node_tree
    link = net.links.new
    def node(kind, **inputs):
        ob = net.nodes.new("ShaderNode" + kind)
        for key, value in inputs.items():
            ob.inputs[key].default_value = value
        return ob

    def preserve(src, dest):
        if src.is_linked:
            link(src.links[0].from_socket, dest)
        else:
            dest.default_value = src.default_value

    size, width, relief, pitch, stretch = _FINISH[family]
    coord = node("TexCoord").outputs["Object"]
    patches = node("TexNoise", Scale=1./size, Detail=4., Roughness=.63)
    link(coord, patches.inputs["Vector"])
    # Profiles vary over centimetres. Modulate the existing fine-grained
    # roughness rather than discarding texture maps and turned annular bands.
    delta = node("MapRange")
    for k, v in (("From Min", .27), ("From Max", .73), ("To Min", -.56*width),
                 ("To Max", .44*width)):
        delta.inputs[k].default_value = v
    link(patches.outputs["Fac"], delta.inputs["Value"])
    add = node("Math")
    add.operation = "ADD"
    add.use_clamp = True
    rough = bs.inputs["Roughness"]
    preserve(rough, add.inputs[0])
    link(delta.outputs["Result"], add.inputs[1])
    link(add.outputs[0], rough)

    mapping = node("Mapping", Scale=stretch)
    link(coord, mapping.inputs["Vector"])
    grain = node("TexNoise", Scale=1./pitch, Detail=2., Roughness=.56)
    link(mapping.outputs["Vector"], grain.inputs["Vector"])
    bump = node("Bump", Strength=.32, Distance=relief)
    link(grain.outputs["Fac"], bump.inputs["Height"])
    normal = bs.inputs["Normal"]
    if normal.is_linked:
        link(normal.links[0].from_socket, bump.inputs["Normal"])
    link(bump.outputs["Normal"], normal)
    if family in ("panel", "mat"):
        # Traces left by wiping a coated surface are strongest at grazing angles.
        mix = node("MixRGB", Fac=.23 if family == "mat" else .125)
        mix.blend_type = "MULTIPLY"
        base = bs.inputs["Base Color"]
        preserve(base, mix.inputs[1])
        link(patches.outputs["Fac"], mix.inputs[2])
        link(mix.outputs[0], base)
    if family == "gripper":
        bs.inputs["Specular IOR Level"].default_value = .41
        bs.inputs["Metallic"].default_value = .58
    if family == "ground" and "bearing ball" not in mat.name.lower():
        # Radial tangent stays centred on the bearing even when it is carried.
        tangent = node("Tangent")
        tangent.direction_type = "RADIAL"
        tangent.axis = "Z"
        link(tangent.outputs["Tangent"], bs.inputs["Tangent"])
        bs.inputs["Anisotropic"].default_value = .46
    elif family == "machined":
        # Linear grain follows the local X axis rather than a radial tangent.
        tangent = node("VectorTransform")
        tangent.vector_type = "VECTOR"
        tangent.convert_from = "OBJECT"
        tangent.convert_to = "WORLD"
        tangent.inputs["Vector"].default_value = (1., 0., 0.)
        link(tangent.outputs["Vector"], bs.inputs["Tangent"])
        bs.inputs["Anisotropic"].default_value = .28


def _backboard(g, task):
    """Dress only the known common rear panels. Dedicated cabinets have their own trim."""
    if task not in {"typec", "typea", "icsp", "ffc", "m2", "m3", "rail", "spindle"}:
        return
    block, wheel, plain = g["block"], g["wheel"], g["plain"]
    steel, dark, base = g["chrome"], g["poly"], g["base"]
    def part(name, pos, dims, mat, edge=.4):
        ob = block(name, tuple(x*.5 for x in dims), mat, edge)
        ob.location = pos

    def stud(x, y, z, radius, length, mat, n=32):
        ob = wheel("Fitting", radius, length*.5, mat, .14, n=n)
        ob.rotation_euler[1] = -1.57079632679
        ob.location = (x, y, z)

    # Rear panel's front plane is x=752.75. The existing wiring duct ends
    # at z=108.5. All new details remain flush against this panel.
    if task == "spindle":
        # spindlering.appearance.backboard mounts the louvres flush with
        # the splash guard at x=771. The common rear support subsequently
        # covers that surface. Seat the entire passive fixture on its face.
        trim = {"Rear panel", "Slot", "Turned edge", "Gauge bracket",
                "Double ended buffer", "Shoulder ring", "Pin gauge check length",
                "Knurl seam", "Inventory plate", "Foil", "Foil margin",
                "Legend rule", "Tool field"}
        fasteners = {"Flat bearing washer", "Captive bolt", "Countersink", "Cross bit"}
        for ob in g["s"].objects:
            x, y, z = ob.location
            if 735 < x < 771 and abs(y) < 375 and 117 < z < 440:
                kind = ob.name.partition(".")[0]
                # The support's own screws (x <= 752.52) stay on the support.
                if (kind in trim or ob.name.startswith("Print ")
                        or (kind in fasteners and x > 753.)):
                    ob.location.x -= 18.25
        return

    # A recessed service strip with capped test jacks and screw-retained cover.
    # Position varies by workshop layout, never by the selected target or arm.
    center = 166. if task in ("typea", "m3", "rail") else -169.
    accent = plain("Panel collar", (.08, .235, .218), .47, .08)
    part("Junction gasket", (751., center, 178.), (4., 174., 59.), dark, 1.8)
    part("Die cast junction box", (742., center, 178.), (16., 172., 57.), g["panel"], 2.)
    part("Fascia", (733.8, center, 178.), (1., 167., 52.), base)
    for h in (-1., 1.):
        for k in (-1., 1.):
            stud(733., center + h*76, 178. + 19*k, 2.47, 1.5, steel)
            stud(732.2, center + h*76, 178. + 19*k, 1.14, .25, dark, 6)
    for i in range(4):
        y = center + (i - 1.5)*34.
        stud(732., y, 176., 11., 3., steel, 6)
        stud(729., y, 176., 8.93, 4., accent if i == 0 else dark)
        stud(726.7, y, 176., 7.6, 1.1, base)
        stud(726., y, 176., 6.2, .55, dark)
        part("Jack index strip", (733., y, 194.), (.7, 22., 3.5), g["silk"], .18)


def enhance(G, stage):
    """Install one cumulative visual stage before the worker's first frame."""
    if stage not in ("light", "material", "realistic"):
        raise ValueError(stage)
    task = G["cfg"].get("task", "typec")
    _light_room(G, _FAMILY.get(task, "assembly"))
    if stage == "light":
        return
    for mat in G["b"].data.materials:
        if not mat.users or not mat.use_nodes:
            continue
        bs = mat.node_tree.nodes.get("Principled BSDF")
        if bs is not None:
            family = _family(mat, bs)
            if family:
                _finish(mat, bs, family)
    if stage == "realistic":
        _backboard(G, task)
