"""Optional optical layers for the network bench. Scene units are millimetres.

All geometry added here is fixed to the existing back of the bench. The camera,
the moving bodies and the native contact geometry remain owned by the renderer.
"""


def _lighting(g):
    scene, cfg = g["s"], g["cfg"]
    # Replace the close-in crossed studio lights. Keep the existing per-case
    # illumination and temperature controls independent of layout and camera.
    for lamp in scene.objects:
        if lamp.type == "LIGHT":
            lamp.hide_render = True
    net = scene.world.node_tree
    sky = net.nodes["Background"]
    # Keep bright off-frame surfaces in the reflection of the black oxide.
    env = net.nodes.new("ShaderNodeTexEnvironment")
    hdr = g["Path"](__file__).resolve().parents[1] / "milli_living/maps/studio_small_09_1k.hdr"
    env.image = g["b"].data.images.load(str(hdr), check_existing=True)
    net.links.new(env.outputs[0], sky.inputs["Color"])
    sky.inputs["Strength"].default_value = .38 * cfg["light"]
    warm = cfg["warm"]

    def area(name, position, aim, energy, width, height, rgb):
        color = (rgb[0] * (1. + warm), rgb[1], rgb[2] * (1. - warm))
        g["light"](name, position, aim, energy * cfg["light"], width, height, color)

    # A line fixture above the front edge, side daylight, and a much dimmer
    # strip under the rear shelf. Narrow reflections trace the plug and rails.
    area("Bench LED", (213, 96, 648), (362, -28, 0), 1920000, 742, 85,
         (1., .947, .84))
    area("Left clerestory", (172, 590, 436), (396, -108, 32), 5960000, 278, 395,
         (.72, .855, 1.))
    area("Under shelf", (665, -74, 411), (413, -46, 4), 414000, 526, 47,
         (1., .855, .675))
    # Low, broad bounce from the open side. This also lights the underside
    # of the wrist without parenting a light to the moving sensor.
    area("Aisle return", (-46, -220, 133), (334, 86, 136), 871000, 318, 199,
         (1., .94, .865))


def _surface(mat, rough, spread, pattern, stain=0., relief=0.):
    """Modulate the measured colour and original relief in object space."""
    tree = mat.node_tree
    inputs = tree.nodes["Principled BSDF"].inputs
    connect = tree.links.new
    coords = tree.nodes.new("ShaderNodeTexCoord").outputs["Object"]

    def texture(scale):
        vector = tree.nodes.new("ShaderNodeVectorMath")
        vector.operation = "MULTIPLY"
        connect(coords, vector.inputs[0])
        vector.inputs[1].default_value = scale
        noise = tree.nodes.new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = 1.
        noise.inputs["Detail"].default_value = 4.
        noise.inputs["Roughness"].default_value = .61
        connect(vector.outputs[0], noise.inputs["Vector"])
        return noise.outputs["Fac"]

    def remap(value, lo, hi):
        ramp = tree.nodes.new("ShaderNodeMapRange")
        ramp.inputs["From Min"].default_value = .27
        ramp.inputs["From Max"].default_value = .73
        ramp.inputs["To Min"].default_value = lo
        ramp.inputs["To Max"].default_value = hi
        connect(value, ramp.inputs["Value"])
        return ramp.outputs["Result"]

    grain = texture(pattern)
    variation = remap(grain, rough - spread, rough + spread)
    socket = inputs["Roughness"]
    if socket.is_linked:
        # Preserve the microtexture of the original coating at grazing angles.
        mix = tree.nodes.new("ShaderNodeMixRGB")
        mix.inputs[0].default_value = .68
        connect(socket.links[0].from_socket, mix.inputs[1])
        connect(variation, mix.inputs[2])
        variation = mix.outputs[0]
    connect(variation, socket)
    if stain:
        # Centimetre-scale wiping marks, independent from the tool marks.
        mottling = texture((.031, .012, .029))
        base = inputs["Base Color"]
        color = tree.nodes.new("ShaderNodeMixRGB")
        color.blend_type = "MULTIPLY"
        color.inputs[0].default_value = 1.
        if base.is_linked:
            connect(base.links[0].from_socket, color.inputs[1])
        else:
            color.inputs[1].default_value = base.default_value
        connect(remap(mottling, 1. - stain, 1. + stain * .3), color.inputs[2])
        connect(color.outputs[0], base)
    if relief:
        bump = tree.nodes.new("ShaderNodeBump")
        bump.inputs["Strength"].default_value = .36
        bump.inputs["Distance"].default_value = relief
        connect(grain, bump.inputs["Height"])
        normal = inputs["Normal"]
        if normal.is_linked:
            connect(normal.links[0].from_socket, bump.inputs["Normal"])
        connect(bump.outputs["Normal"], normal)


def _oxide(mat, level):
    # Lift the oxide's linear reflectance floor while retaining the registered
    # colour and wear patterns. Avoid brightening the sensor image globally.
    tree = mat.node_tree
    sockets = tree.nodes["Principled BSDF"].inputs
    base = sockets["Base Color"]
    tint = tree.nodes.new("ShaderNodeMixRGB")
    tint.blend_type = "ADD"
    tint.inputs[0].default_value = 1.
    tint.inputs[2].default_value = (.91 * level, .964 * level, level, 1.)
    tree.links.new(base.links[0].from_socket, tint.inputs[1])
    tree.links.new(tint.outputs[0], base)
    sockets["Metallic"].default_value = .49
    sockets["Specular IOR Level"].default_value = .44
    sockets["Coat Weight"].default_value = .15
    sockets["Coat Roughness"].default_value = .29


def _finishes(g):
    mats = g["b"].data.materials
    # Matte laminate, powder coating, PVC and cut metal respond differently
    # even where their diffuse values are close.
    _surface(mats["Measured desktop"], .46, .20, (.043, .315, .11), .215, .083)
    _surface(mats["EMC enamel"], .41, .085, (.62, .63, .62), .073, .023)
    _surface(mats["Powder satin"], .43, .10, (.55, .26, .48), .12, .024)
    pvc = mats["Cat 6 UTP PVC"]
    _surface(pvc, .318, .086, (.22, .22, .22))
    pvc.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (
        .012, .119, .389, 1.)
    _surface(mats["Grey elastomer"], .56, .075, (.68, .68, .68))
    _surface(mats["Dull graphite PC"], .405, .075, (.37, .37, .37))
    _surface(mats["Clear polycarbonate"], .068, .034, (.2, .33, .24))
    _surface(g["pale"], .295, .076, (.22, .22, .22), .055)
    for name, direction, roughness in (
            ("Stamped nickel", (.77, 2.65, .047), .26),
            ("CNC aluminium", (.041, 1.24, .93), .31),
            ("Zinc plate", (.046, .88, .77), .36),
            ("Brushed extrusion", (1.7, 1.7, .043), .315)):
        material = mats[name]
        _surface(material, roughness, .125, direction, .095, .008)
        inputs = material.node_tree.nodes["Principled BSDF"].inputs
        if "Anisotropic" in inputs:
            inputs["Anisotropic"].default_value = .32

    _surface(g["base"], .33, .125, (.38, .65, .105), .067, .011)
    _oxide(g["base"], .022)
    for mat in mats:
        if mat.name.startswith(("AC calibration A ", "AC-One black oxide")):
            # Keep calibrated colour masks on their original jaw meshes.
            _surface(mat, .346, .164, (.29, 1.34, .052), .10, .011)
            _oxide(mat, .021)
    # Curves use the same polymer as the injection-moulded bend relief but
    # have a smoother, continuously extruded surface.
    for obj in g["s"].objects:
        if obj.name.startswith(("Dynamic UTP lead", "Test cable", "Installed UTP")):
            jacket = obj.data.materials[0].copy()
            jacket.name = "Extruded " + obj.data.materials[0].name
            inputs = jacket.node_tree.nodes["Principled BSDF"].inputs
            inputs["Coat Weight"].default_value = .39
            inputs["Coat Roughness"].default_value = .20
            obj.data.materials[0] = jacket


def _backplane(g):
    """ESD common point and inspection slip, entirely behind the work area."""
    import hardware as hw

    # Rear boards start at x=752.75. Keep clear of the seam and wire trough.
    metal, dark, ink = hw.ss, hw.shade, g["poly"]
    ochre = g["plain"]("ESD yellow", (.84, .51, .043), .405, .014)
    earth = g["plain"]("Bonding lead", (.026, .174, .091), .415, 0.)
    paper = g["plain"]("Inspection stock", (.697, .697, .617), .71, 0.)
    p = hw.loc(hw.I, (752.75, 245., 197.))
    # Mount the housing with two flanged ears on the rear board.
    for sign in (-1., 1.):
        hw.box(p, "Fixing ear", (-1.5, sign * 82., 0.), (3., 22., 44.), metal, 1.2)
        for z in (-14., 14.):
            hw.torx(p, (-3., sign * 84., z), 3.34, a=sign * z * .03)
    hw.box(p, "Bonding enclosure", (-9.6, 0, 0), (19.2, 152., 60.), dark, 2.3)
    hw.box(p, "ESD face strip", (-19.41, 0, 0), (.46, 146., 54.), ochre, .2)
    hw.tag(p, "ESD   COMMON   POINT", (-19.68, 0., 16.2), 7.8, ink, bold=True)
    for sign in (-1., 1.):
        hw.torx(p, (-19.64, sign * 66., 0.), 2.55, a=.31 * sign)
    for y in (-38., 0., 38.):
        hw.cylinder(p, "Bonding boss", (-21., y, -7.), 9.8, 3.2, ink, hw.AX, .7)
        hw.cylinder(p, "Snap ring", (-23., y, -7.), 6.6, 1.9, metal, hw.AX, .52, 3.2)
        hw.cylinder(p, "Snap centre", (-23.6, y, -7.), 3.07, .43, dark, hw.AX, .18)
    hw.cylinder(p, "Bonding plug", (-29., 38., -7.), 7.15, 11., earth, hw.AX, 1.5)
    # The far end terminates in a crimp under a bolted lug on the metallic
    # trough cover (front plane x=717.8). Keep this path visible at approach.
    hw.cylinder(p, "Ground washer", (-36., 92., -115.), 9., 2.2, metal, hw.AX, .47)
    hw.box(p, "Crimp tang", (-37.8, 92., -121.), (1.6, 8.2, 16.), hw.brass, .58)
    hw.torx(p, (-38.6, 92., -115.), 4.1, a=.57)
    hw.cylinder(p, "Crimp barrel", (-40., 92., -130.), 3.35, 11., earth, w=.72)
    hw.curve(p, "Earth jumper", [(-34., 38., -7.), (-53., 38., -14.),
                                 (-56., 36., -85.), (-55., 49., -142.),
                                 (-46., 80., -153.), (-40., 92., -136.),
                                 (-40., 92., -131.)], 2.22, earth)
    # Paper and a folded retaining lip on the other half of the panel.
    q = hw.loc(hw.I, (752.75, -263., 212.), (.023, 0., 0.))
    hw.box(q, "Service card", (-.16, 0., 0.), (.32, 125., 92.), paper, .12)
    hw.box(q, "Clip", (-1.31, 0., 43.1), (2., 40., 8.), metal, .81)
    hw.tag(q, "BENCH   INSPECTION", (-.37, 0., 29.), 7.35, ink, bold=True)
    for i, label in enumerate(("DATE", "GROUND", "LEADS", "CHECKED")):
        hw.box(q, "Print rule", (-.36, 0., 19. - 14. * i), (.055, 109., .66), dark)
        hw.tag(q, label, (-.39, 36., 12. - 14. * i), 4.1, dark)
    hw.box(q, "Print rule", (-.36, 0., -37.), (.055, 109., .66), dark)
    for y in (-54.5, -30., -5., 20., 54.5):
        hw.box(q, "Print rule", (-.36, y, -9.), (.055, .55, 56.), dark)


def enhance(G, stage):
    """Apply a cumulative visual profile after assembly, before the first frame."""
    if stage not in ("light", "material", "realistic"):
        raise ValueError(f"Unknown network bench visual profile: {stage!r}")
    _lighting(G)
    if stage != "light":
        _finishes(G)
    if stage == "realistic":
        _backplane(G)
