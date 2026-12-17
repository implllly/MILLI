"""Optional Cycles finishes for Everyday. All distances here are millimetres.

The rig is fixed in the room. Every small-scale texture is evaluated in its
part's local frame so the same finish is visible from all sensor positions.
"""
from mathutils import Vector

from artkit import MATS, ROOTS, SCENE, bead, linear, paint, wire
from interior import area


def _shader(key):
    return MATS[key].node_tree.nodes["Principled BSDF"]


def _set(key, **values):
    bs = _shader(key)
    for socket, value in values.items():
        bs.inputs[socket.replace("_", " ")].default_value = value


def _room(category):
    # A divided window casts one soft shadow. The narrow mullion splits the
    # reflection on clear resin and chrome. Keep the panes in one plane.
    for name in ("Window", "Diffuser", "Narrow rim"):
        SCENE.objects[name].hide_render = True
    world = SCENE.world.node_tree.nodes["Background"]
    world.inputs["Strength"].default_value = .21
    desk = category in ("desk", "stapler")
    side = -1 if desk else 1
    center = Vector((350, 0, 35))
    # Side window for sewing, a higher diffuse source in the laundry nook.
    x, z, power = {
        "wardrobe": (291, 433, 22.4),
        "laundry": (197, 677, 28.8),
        "photo": (498, 466, 24.8),
        "desk": (217, 597, 23.9),
        "stapler": (372, 557, 22.7),
        "buds": (160, 535, 21.5),
    }[category]
    window = Vector((x, side*694, z))
    axis = Vector((side*694, center.x-x, 0)).normalized()
    for offset, width, share in ((-83., 210., .655), (128., 130., .345)):
        delta = axis*offset
        area("Window pane", window+delta, center+delta, power*share,
             width, 518., (.79, .89, 1.))
    # Daylight bounced off the ceiling prevents crushed blacks in the jaws.
    area("Ceiling return", (291, -158*side, 855), center, 4.25,
         735., 565., (1., .97, .92))
    if category == "buds":
        # Match the existing linen shade, centred at (632, -319, 265).
        # Separate downward pool and radiance of the shade lining.
        shade = _shader("linen")
        shade.inputs["Emission Color"].default_value = (1., .56, .24, 1.)
        shade.inputs["Emission Strength"].default_value = 1.05
        lamp = area("Reading light pool", (632, -319, 183), (632, -319, 0),
                    .92, 178., 178., (1., .55, .27))
        lamp.data.shape = "DISK"
        area("Linen diffusion", (525, -246, 278), center, .96,
             94., 167., (1., .68, .41))
        # Light returned from the wall behind the arm. Its reflection follows
        # the lower edge of the jaw rather than flattening the top of the case.
        area("Window return", (7, -358, 201), (361, 0, 126), 1.48,
             287., 369., (1., .96, .89))
    else:
        area("Wall return", (608, -434*side, 310), center,
             4.4 if category == "photo" else 3.25, 308., 397.,
             (1., .84, .69))
    SCENE.view_settings.exposure = -.16


def _finish(key, roughness, period, relief, *, brush=(1., 1., 1.), coat=None):
    """Vary reflectance across the part and add much finer surface relief.

    Keep calibrated colours, grain maps and the original fine bump signal.
    Periods describe local XYZ spacing. Relief is expressed in micrometres.
    """
    nt = MATS[key].node_tree
    bs = _shader(key)
    new, link = nt.nodes.new, nt.links.new
    coords = new("ShaderNodeTexCoord").outputs["Object"]

    def noise(size, stretch):
        vector = new("ShaderNodeVectorMath")
        vector.operation = "MULTIPLY"
        vector.inputs[1].default_value = tuple(1000./(size*x) for x in stretch)
        link(coords, vector.inputs[0])
        tex = new("ShaderNodeTexNoise")
        tex.inputs["Scale"].default_value = 1.
        tex.inputs["Detail"].default_value = 3.
        tex.inputs["Roughness"].default_value = .59
        link(vector.outputs[0], tex.inputs["Vector"])
        return tex.outputs["Fac"]

    def bounds(signal, low, high):
        m = new("ShaderNodeMapRange")
        m.inputs["From Min"].default_value = .225
        m.inputs["From Max"].default_value = .775
        m.inputs["To Min"].default_value = low
        m.inputs["To Max"].default_value = high
        link(signal, m.inputs["Value"])
        return m.outputs["Result"]

    # The polish on a broad painted panel varies more slowly than its texture.
    polish = noise(period*13., (1.3, 1., 1.))
    rough = bs.inputs["Roughness"]
    value = bounds(polish, *roughness)
    if rough.is_linked:
        mix = new("ShaderNodeMixRGB")
        mix.inputs[0].default_value = .58
        link(rough.links[0].from_socket, mix.inputs[1])
        link(value, mix.inputs[2])
        value = mix.outputs[0]
    link(value, rough)
    bump = new("ShaderNodeBump")
    bump.inputs["Distance"].default_value = relief*1.e-6
    bump.inputs["Strength"].default_value = .45
    link(noise(period, brush), bump.inputs["Height"])
    normal = bs.inputs["Normal"]
    if normal.is_linked:
        link(normal.links[0].from_socket, bump.inputs["Normal"])
    link(bump.outputs["Normal"], normal)
    if coat:
        link(bounds(polish, *coat), bs.inputs["Coat Roughness"])
        link(bump.outputs["Normal"], bs.inputs["Coat Normal"])


def _pigment(key, color, amount):
    """Blend a diffuse pigment with a mapped albedo, preserving its detail."""
    tree = MATS[key].node_tree
    base = _shader(key).inputs["Base Color"]
    mix = tree.nodes.new("ShaderNodeMixRGB")
    mix.inputs[0].default_value = amount
    tree.links.new(base.links[0].from_socket, mix.inputs[1])
    mix.inputs[2].default_value = (*linear(color), 1.)
    tree.links.new(mix.outputs[0], base)


def _surfaces(category):
    # Keep the robot's per-vertex measurements, including the registered fingers.
    _set("porcelain", Metallic=.025, Coat_Weight=.19)
    _set("cast", Metallic=.33, Coat_Weight=.12)
    _set("oxide", Metallic=.49, Anisotropic=.27)
    _set("jaw", Metallic=.55, Anisotropic=.31)
    for key in ("jaw", "oxide"):
        _pigment(key, "575B5E", .175)
        _finish(key, (.27, .43), .24, 1.5, brush=(1., 1.6, 20.))
    _pigment("cast", "595E62", .12)
    _finish("porcelain", (.27, .46), .55, 5.2, coat=(.19, .32))
    _finish("cast", (.29, .52), .48, 6.8)
    _finish("rubber", (.53, .71), .36, 7.2)
    _finish("alloy", (.22, .39), .14, 2.9, brush=(14., 1., 1.))
    for key in ("ash", "walnut", "oak", "maple"):
        if key in MATS:
            _set(key, Coat_Weight=.16, Coat_IOR=1.47)
            _finish(key, (.37, .60), .71, 12., brush=(1., 14., 1.), coat=(.23, .44))
    if category == "desk":
        _finish("bail", (.14, .27), .17, 1.9, brush=(1., 9., 1.))
        _finish("milled", (.18, .32), .13, 2.5, brush=(1., 16., 1.))
        _finish("fibre", (.59, .76), .17, 8.2, brush=(3., 1., 1.))
    elif category == "stapler":
        _finish("bordeaux", (.24, .34), .36, 4.2, coat=(.11, .21))
        _finish("wire steel", (.16, .33), .15, 2.1, brush=(14., 1., 1.))
        _finish("cutting", (.55, .73), .27, 6.7)
    elif category == "photo":
        # Leave the optic profile, index of refraction and transmission intact.
        _finish("anodized", (.27, .44), .21, 2.6)
        _finish("nickel", (.15, .33), .16, 2.2, brush=(1., 9., 1.))
        _finish("nappa", (.44, .63), .27, 5.2, brush=(1., 3., 1.))
    elif category == "laundry":
        _finish("ABS white", (.28, .42), .45, 4.8, coat=(.16, .28))
        _finish("soap", (.21, .36), .31, 2.9, coat=(.10, .18))
        _finish("plate", (.21, .39), .16, 2.1, brush=(1., 20., 1.))
    elif category == "wardrobe":
        _finish("brass", (.21, .44), .13, 2.4, brush=(8., 1., 1.))
        _finish("aged", (.32, .51), .2, 3.7)
        for key in ("jeans", "blue edge", "twill"):
            _set(key, Sheen_Weight=.28)
            _finish(key, (.55, .76), .21, 15., brush=(1., 3., 1.))
    if category != "buds":
        return
    # The polished case and earbud use a clear layer over white moulded resin.
    # The cavity and the compliant tips have much broader highlights.
    _set("china", Base_Color=(*linear("F6F7F9"), 1.), IOR=1.52,
         Coat_Weight=.65, Coat_IOR=1.50)
    _finish("china", (.112, .168), .48, .55, coat=(.069, .115))
    # A smooth tool finish inside the lid avoids blotchy grazing reflections
    # after denoising at the onboard resolution.
    _set("china inner", Base_Color=(*linear("EAECEF"), 1.), Coat_Weight=.22,
         Roughness=.249, Coat_Roughness=.133)
    _set("soft", Base_Color=(*linear("E7E5DF"), 1.), IOR=1.42,
         Sheen_Weight=.065, Subsurface_Weight=.24, Subsurface_Scale=.00064,
         Subsurface_Radius=(1., .91, .78))
    _finish("soft", (.5, .66), .15, 3.2)
    _set("weave", Metallic=.79, Base_Color=(*linear("666972"), 1.))
    _set("case joint", Base_Color=(*linear("9EA5AC"), 1.))
    _set("base alloy", Roughness=.298, Metallic=.84, Anisotropic=.38)
    # Control the broad reflection of the lamp through the timber's varnish.
    _set("ash", Coat_Weight=.095, IOR=1.43)
    _set("oak", Coat_Weight=.11, IOR=1.44)
    _finish("station", (.37, .58), .24, 4.8)
    _finish("rail", (.12, .26), .095, 1.5, brush=(1., 12., 1.))


def _earbud_details():
    from buds_shape import CASE_W, CASE_D, DECK, SIDES, stadium

    case = ROOTS["case"]
    # The shell to deck joint follows the CAD footprint and ends below the cap.
    paint("Mould join", "C6CBD0", .34)
    wire(case, "Mould join", stadium(CASE_W, CASE_D, DECK-.34, n=56),
         .048, closed=True, soft=False)
    bead(case, "Mould join", (-CASE_D/2-.002, 0., 22.45),
         .413, .028, (0, 90, 0))
    # Two annular witness marks of the machined rests.
    for k, _ in SIDES:
        ring = ROOTS["rest_"+k]
        for r in (11.96, 12.14):
            bead(ring, "darksteel", (0., 0., 2.39), r, .028)


def _woven_tape():
    """Bind the moving zipper tape to its undeformed garment coordinates."""
    from wardrobe_art import DESIGN, DYNAMIC

    # Rows correspond to the free end, individual teeth and the fixed cloth
    # in wardrobe_art.update. That function only updates vertex positions.
    rows = (-10., -4., 2., 6., *DESIGN["row"], 131., 145., 164.)
    for obj, across, height in DYNAMIC:
        mesh = obj.data
        material = mesh.materials[0].copy()
        mesh.materials[0] = material
        nt = material.node_tree
        # Only replace the texture input for this piece. Stationary panels
        # share the original material and must never sample an absent attribute.
        sockets = [link.to_socket for link in nt.links
                   if link.from_node.type == "TEX_COORD" and link.from_socket.name == "Object"]
        if not sockets:
            continue
        rest = mesh.attributes.new("garment_rest", "FLOAT_VECTOR", "POINT")
        data = [mm*.001 for y in rows for x in across for mm in (-4.-x, y, 1.88+height)]
        rest.data.foreach_set("vector", data)
        src = nt.nodes.new("ShaderNodeAttribute")
        src.attribute_name = rest.name
        for socket in sockets:
            nt.links.new(src.outputs["Vector"], socket)


def enhance(cfg, stage):
    """Apply the selected cumulative stage after building the asset graph."""
    if stage not in ("light", "material", "realistic"):
        raise ValueError(f"unknown Everyday look {stage!r}")
    if "product" in cfg or "objects" in cfg.get("layout", {}):
        # Expansion rooms build their own HDR lighting and calibrated UV maps.
        # The common exposure, seed variation and render budget still apply.
        return
    category = cfg["category"]
    _room(category)
    if stage != "light":
        _surfaces(category)
    if stage == "realistic" and category == "buds":
        _earbud_details()
    if stage == "realistic" and category == "wardrobe":
        _woven_tape()
