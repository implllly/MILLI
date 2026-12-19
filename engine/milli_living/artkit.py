"""Small CAD and surface library used only inside Blender. Drawing units are mm."""
from math import pi, cos, sin, radians
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector, Euler, Quaternion

DIR = Path(__file__).resolve().parent
SCENE = bpy.context.scene
RGB = {}
MATS = {}
ROOTS = {}
FONT = None
MAST_CUTOUT = False


def linear(colour):
    if isinstance(colour, str):
        srgb = [int(colour[i:i+2], 16)/255. for i in (0, 2, 4)]
        return tuple(x/12.92 if x <= .04045 else ((x+.055)/1.055)**2.4 for x in srgb)
    return tuple(colour)


def paint(name, colour, rough=.48, metal=0., *, grain=0., scale=.35, sheen=0.,
          coat=0., glass=0., anisotropy=0., texture="", tint=None, roughmap=True,
          stretch=(1., 1., 1.), attribute=None, ior=1.48, pebble=False):
    """Principled substrate with real-scale texture, fine roughness and relief."""
    mat = bpy.data.materials.new(name)
    MATS[name] = mat
    mat.use_nodes = True
    net = mat.node_tree
    nodes = net.nodes
    link = net.links.new
    bs = nodes.get("Principled BSDF")
    color = linear(colour)
    RGB[name] = color
    for key, v in {"Base Color": (*color, 1.), "Roughness": rough, "Metallic": metal,
                   "IOR": ior, "Coat Weight": coat, "Coat Roughness": max(.055, rough*.56),
                   "Anisotropic IOR Level": anisotropy, "Transmission Weight": glass,
                   "Sheen Weight": sheen, "Sheen Roughness": .6}.items():
        if key in bs.inputs:
            bs.inputs[key].default_value = v
    if attribute:
        vc = nodes.new("ShaderNodeVertexColor")
        vc.layer_name = attribute
        link(vc.outputs["Color"], bs.inputs["Base Color"])
    if not (texture or grain):
        return mat
    coord = nodes.new("ShaderNodeTexCoord")
    mapping = nodes.new("ShaderNodeVectorMath")
    mapping.operation = "MULTIPLY"
    mapping.inputs[1].default_value = tuple(s*1000./scale for s in stretch)
    link(coord.outputs["Object"], mapping.inputs[0])
    tex = mapping.outputs[0]

    def multiply(source, tint, amount=1.):
        m = nodes.new("ShaderNodeMixRGB")
        m.blend_type = "MULTIPLY"
        m.inputs["Fac"].default_value = amount
        m.inputs[2].default_value = (*linear(tint), 1.)
        link(source, m.inputs[1])
        return m.outputs[0]

    def noise_at(scale, detail=3.):
        n = nodes.new("ShaderNodeTexNoise")
        n.inputs["Scale"].default_value = scale
        n.inputs["Detail"].default_value = detail
        n.inputs["Roughness"].default_value = .66
        link(tex, n.inputs[0])
        return n.outputs[0]

    def limit(src, a, c):
        v = nodes.new("ShaderNodeMapRange")
        v.inputs["From Min"].default_value = .18
        v.inputs["From Max"].default_value = .83
        v.inputs["To Min"].default_value = a
        v.inputs["To Max"].default_value = c
        link(src, v.inputs[0])
        return v.outputs[0]
    if texture:
        def picture(suffix, data=True):
            node = nodes.new("ShaderNodeTexImage")
            node.image = bpy.data.images.load(str(DIR/"maps"/(texture+"_"+suffix+".jpg")),
                                              check_existing=True)
            if data:
                node.image.colorspace_settings.name = "Non-Color"
            node.projection = "BOX"
            node.projection_blend = .22
            link(tex, node.inputs["Vector"])
            return node.outputs[0]
        if texture in ("wood_table_001", "leather_white", "denim_fabric", "plywood"):
            link(multiply(picture("diff_2k", False), color), bs.inputs["Base Color"])
        elif tint:
            link(multiply(limit(noise_at(54., 4.), .82, 1.13), color),
                 bs.inputs["Base Color"])
        if roughmap:
            link(limit(picture("rough_1k"), max(.04, rough-.13), min(1., rough+.16)),
                 bs.inputs["Roughness"])
        # The tangent of a box projection depends on the face. Project the height
        # detail through a bump node so it remains attached on curved products.
        channels = nodes.new("ShaderNodeSeparateColor")
        link(picture("nor_gl_2k"), channels.inputs[0])
        source = channels.outputs[1]
    else:
        source = noise_at(1., 3.)
        if pebble:
            vor = nodes.new("ShaderNodeTexVoronoi")
            vor.feature = "DISTANCE_TO_EDGE"
            vor.inputs["Scale"].default_value = 1.
            link(tex, vor.inputs[0])
            source = limit(vor.outputs["Distance"], .57, 1.)
            cut = nodes.new("ShaderNodeMixRGB")
            cut.inputs[0].default_value = .24
            link(vor.outputs["Distance"], cut.inputs[1])
            link(noise_at(2.), cut.inputs[2])
            source = cut.outputs[0]
        rough_source = noise_at(.18, 5.)
        if not attribute and not glass:
            link(multiply(limit(rough_source, .79, 1.14), color), bs.inputs["Base Color"])
        link(limit(rough_source, max(.025, rough-.10), min(.98, rough+.115)),
             bs.inputs["Roughness"])
    if grain:
        bump = nodes.new("ShaderNodeBump")
        bump.inputs["Distance"].default_value = grain*.001
        bump.inputs["Strength"].default_value = .58
        link(source, bump.inputs["Height"])
        link(bump.outputs[0], bs.inputs["Normal"])
    return mat


def mat(k):
    return MATS[k] if isinstance(k, str) else k


def put(obj, parent, p=(0, 0, 0), rot=(0, 0, 0)):
    SCENE.collection.objects.link(obj)
    if parent is not None:
        obj.parent = parent
    obj.location = tuple(.001*x for x in p)
    if isinstance(rot, Quaternion):
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = rot
    else:
        obj.rotation_euler = Euler(tuple(radians(t) for t in rot), "XYZ")
    return obj


def group(parent, name, p=(0, 0, 0), rot=(0, 0, 0)):
    return put(bpy.data.objects.new(name, None), parent, p, rot)


def frame(key):
    if key not in ROOTS:
        ROOTS[key] = group(None, key)
    return ROOTS[key]


def fillet(obj, size, segments=3):
    if size > 0.:
        mod = obj.modifiers.new("Machined radius", "BEVEL")
        mod.width = size*.001
        mod.segments = segments
        mod.limit_method = "ANGLE"
        mod.angle_limit = .52
        mod.harden_normals = True
        mod.use_clamp_overlap = True
        normal = obj.modifiers.new("Face normals", "WEIGHTED_NORMAL")
        normal.keep_sharp = True
    return obj


def mesh(parent, k, vertices, faces, p=(0, 0, 0), rot=(0, 0, 0), edge=0.,
         smooth=False, name=None, metres=False):
    label = name or mat(k).name
    geom = bpy.data.meshes.new(label)
    v = np.asarray(vertices, dtype=float)
    if not metres:
        v = v*.001
    geom.from_pydata(v.tolist(), [], faces.tolist() if isinstance(faces, np.ndarray) else faces)
    geom.materials.append(mat(k))
    if smooth:
        geom.polygons.foreach_set("use_smooth", np.ones(len(geom.polygons), dtype=bool))
        if smooth is not True and hasattr(geom, "set_sharp_from_angle"):
            geom.set_sharp_from_angle(angle=radians(smooth))
    geom.update()
    return fillet(put(bpy.data.objects.new(label, geom), parent, p, rot), edge)


def extrude(parent, k, path, z, p=(0, 0, 0), edge=0., rot=(0, 0, 0)):
    n = len(path)
    verts = [(x, y, h) for h in (-z*.5, z*.5) for x, y in path]
    faces = [tuple(reversed(range(n))), tuple(range(n, 2*n))]
    faces += [(i, (i+1) % n, (i+1) % n+n, i+n) for i in range(n)]
    return mesh(parent, k, verts, faces, p, rot, edge, 33.)


def slab(parent, k, p, size, r=0., edge=0., rot=(0, 0, 0), n=6):
    x, y, z = size
    a, b = x*.5, y*.5
    # Only the fixed horizontal finish and substrate at the support plane.
    # Workpieces and robot links are attached to named frames.
    if (MAST_CUTOUT and parent is None and -1.0 <= p[2]+z*.5 <= .01
            and p[2] < 0 and not np.any(rot)):
        from bench_panels import panels
        bounds = (p[0]-a, p[1]-b, p[0]+a, p[1]+b)
        pieces = panels(*bounds)
        if pieces != [bounds]:
            station = group(None, "Station panel")
            for u,v,w,h in pieces:
                slab(station, k, ((u+w)*.5, (v+h)*.5, p[2]), (w-u, h-v, z))
            return station
    if not r:
        path = [(-a, -b), (a, -b), (a, b), (-a, b)]
    else:
        r = min(a-.0005, b-.0005, r)
        path = []
        for j, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
            for i in range(n+1):
                t = (j+i/n)*pi/2
                path.append((sx*(a-r)+r*cos(t), sy*(b-r)+r*sin(t)))
    return extrude(parent, k, path, z, p, edge, rot)


def lathe(parent, k, p, profile, edge=0., rot=(0, 0, 0), n=96, closed=True,
          sweep=(0, 360), smooth=36.):
    """Spin (radius,height) points in counter-clockwise section order."""
    start, end = sweep
    loop = end-start >= 359.9999
    N = n if loop else n+1
    angles = np.linspace(radians(start), radians(end), N, endpoint=not loop)
    verts = [(r*cos(a), r*sin(a), h) for r, h in profile for a in angles]
    faces = []
    for j in range(len(profile) - (not closed)):
        a, b = j*N, ((j+1) % len(profile))*N
        faces += [(a+i, a+(i+1) % N, b+(i+1) % N, b+i) for i in range(n)]
    if not loop:
        faces += [tuple(j*N for j in range(len(profile))),
                  tuple(j*N+N-1 for j in reversed(range(len(profile))))]
    return mesh(parent, k, verts, faces, p, rot, edge, smooth)


def tube(parent, k, p, ri, ro, h, edge=0., rot=(0, 0, 0), n=96, sweep=(0, 360)):
    prof = [(ri, -h*.5), (ro, -h*.5), (ro, h*.5), (ri, h*.5)]
    return lathe(parent, k, p, prof, edge, rot, n, sweep=sweep)


def disc(parent, k, p, radius, h, edge=0., rot=(0, 0, 0), n=80):
    pts = [(radius*cos(t*2*pi/n), radius*sin(t*2*pi/n)) for t in range(n)]
    return extrude(parent, k, pts, h, p, edge, rot)


def bead(parent, k, p, radius, section, rot=(0, 0, 0), n=80, sweep=(0, 360)):
    return lathe(parent, k, p, [(radius+section*cos(t*pi/6), section*sin(t*pi/6))
                                for t in range(12)], rot=rot, n=n, sweep=sweep, smooth=True)


def ribbing(parent, k, p, radius, height, depth=.43, count=144, rot=(0, 0, 0)):
    """Alternating fine flutes, one connected shell with real ridge shadows."""
    shape = []
    for i in range(count):
        for u, offset in ((0., -depth), (.22, -depth*.17), (.35, 0.), (.76, 0.), (.88, -depth*.17)):
            a = (i+u)*2.*pi/count
            shape.append(((radius+offset)*cos(a), (radius+offset)*sin(a)))
    return extrude(parent, k, shape, height, p, 0., rot)


def wire(parent, k, points, radius, *, closed=False, soft=True, segments=5):
    path = bpy.data.curves.new("Path", "CURVE")
    path.dimensions = "3D"
    path.resolution_u = segments
    path.bevel_depth = .001*radius
    path.bevel_resolution = 2
    path.use_fill_caps = True
    path.materials.append(mat(k))
    sp = path.splines.new("BEZIER" if soft else "POLY")
    seq = sp.bezier_points if soft else sp.points
    seq.add(len(points)-1)
    for b, p in zip(seq, points):
        v = tuple(.001*x for x in p)
        if soft:
            b.co = v
            b.handle_left_type = b.handle_right_type = "AUTO"
        else:
            b.co = (*v, 1.)
    sp.use_cyclic_u = closed
    return put(bpy.data.objects.new("Cord", path), parent)


def typeface(parent, text, k, p, height, rot=(0, 0, 0), *, align="CENTER",
             tracking=1., weight=0.):
    global FONT
    if FONT is None:
        FONT = bpy.data.fonts.load(str(DIR.parent/"fonts"/"DejaVuSansMono.ttf"))
    curve = bpy.data.curves.new("Marking", "FONT")
    curve.font = FONT
    curve.body = text
    curve.align_x = align
    curve.align_y = "CENTER"
    curve.size = height*.001
    curve.space_character = tracking
    curve.offset = weight*.001
    curve.materials.append(mat(k))
    return put(bpy.data.objects.new("Print", curve), parent, p, rot)


def polar(radius, angle, z=0.):
    t = radians(angle)
    return radius*cos(t), radius*sin(t), z


def arc_text(parent, text, k, radius, angle, z, height, spacing):
    for i, ch in enumerate(text):
        if ch == " ":
            continue
        a = angle+((len(text)-1)*.5-i)*spacing
        typeface(parent, ch, k, polar(radius, a, z), height, (0, 0, a-90))


def screw(parent, p, r=1.3, k="nickel", angle=12., rot=(0, 0, 0)):
    origin = group(parent, "Fastener", p, rot)
    disc(origin, "blackout", (0, 0, -.03), r*1.09, .16, .035, n=24)
    disc(origin, k, (0, 0, .018), r, .19, .07, n=28)
    for a in (angle, angle+90):
        slab(origin, "blackout", (0, 0, .12), (r*1.32, .21*r, .022), r*.065, 0., (0, 0, a), n=2)
    return origin


def print_sheet(parent, p, size, filename, rot=(0, 0, 0), k="silver halide"):
    if k not in MATS:
        m = paint(k, "F8F6EE", .46, coat=.12)
        net = m.node_tree
        im = net.nodes.new("ShaderNodeTexImage")
        im.image = bpy.data.images.load(str(DIR/"maps"/filename), check_existing=True)
        net.links.new(im.outputs[0], net.nodes.get("Principled BSDF").inputs["Base Color"])
    a, b = .5*size[0], .5*size[1]
    xy = [(-a, -b, 0), (a, -b, 0), (a, b, 0), (-a, b, 0)]
    obj = mesh(parent, k, xy, [(0, 1, 2, 3)], p, rot)
    layer = obj.data.uv_layers.new()
    for row, uv in zip(layer.data, ((0, 0), (1, 0), (1, 1), (0, 1))):
        row.uv = uv
    return obj


def book(parent, p, size, title, k, angle=0, color="enamel", thickness=1.5):
    x, y, h = size
    t = thickness
    b = group(parent, "Photography book", p, (0, 0, angle))
    slab(b, "paper", (1., 0., 0), (x-6, y-6, h-2*t), 1., .36)
    for side in (-1, 1):
        slab(b, k, (0., 0., side*(h-t)*.5), (x, y, t), 1., .46)
    slab(b, k, ((t-x)*.5, 0., 0.), (t, y, h), .71, .64)
    spine = group(b, "Title", (-x*.5-.025, 0., 0.), (90., 0., -90.))
    typeface(spine, title, color, (-y*.37, 0., .016), min(h*.65, 13.),
             align="LEFT", tracking=1.08)
    typeface(b, title, color, (x*.21, 0., h*.5+.028), min(y/len(title), 16.), (0., 0., -90.))
    typeface(spine, "I / 7", color, (y*.4, 0., .01), h*.36)
    return b


def succulent(parent, p, seed=12):
    rng = np.random.default_rng(seed)
    oo = group(parent, "Rosette", p)
    paint("soil", "382B1D", .82, grain=.49, scale=2.7)
    for name, col in (("jade", "61785B"), ("sage", "7C926B"), ("moss", "445C3B")):
        paint(name, col, .51, grain=.018, scale=.42, sheen=.22)
    lathe(oo, "ceramic", (0, 0, 0), [(30., 0.), (38., 8.), (44., 76.),
          (43.4, 78.), (39., 78.), (38., 62.), (22., 4.)], edge=.9)
    disc(oo, "soil", (0, 0, 66.), 39., 5., edge=1.)
    for i in range(46):
        a = i*137.5+float(rng.uniform(-7, 7))
        h = 66.+i*.76
        length = float(rng.uniform(48., 69.))*(1.-(i/47)**2*.74)
        pitch = -float(rng.uniform(8., 19.))-i*.98
        width = float(rng.uniform(13., 20.))*(1-i/93)
        vs, fs = [], []
        for j in range(10):
            u = .007+.986*j/9
            rad = width*(sin(u*pi)**.78)*(.7+.5*u)
            for b in range(12):
                angle = pi*b/6.
                vs.append((length*u, rad*cos(angle), .25*rad*sin(angle)+
                           rad*.23*cos(angle)**2+length*.16*u**3))
        for j in range(9):
            for a0 in range(12):
                a1 = (a0+1) % 12
                fs.append((j*12+a0, j*12+a1, j*12+a1+12, j*12+a0+12))
        key = "moss" if i < 15 else "jade" if i < 31 else "sage"
        mesh(oo, key, vs, fs, (0, 0, h), (float(rng.uniform(-12., 12.)), pitch, a), smooth=True)


def rounded(x, y, width, depth, r, n=8):
    points = []
    for j, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        for i in range(n+1):
            t = (j+i/n)*pi/2
            points.append((x+sx*(width/2-r)+r*cos(t), y+sy*(depth/2-r)+r*sin(t)))
    return points


def perforate(parent, k, p, outline, holes, thickness, edge=.0, rot=(0, 0, 0)):
    """Through-cut part with real interior walls, not painted-on black circles."""
    from mathutils.geometry import tessellate_polygon
    def area(path):
        return sum(a[0]*b[1]-b[0]*a[1] for a, b in zip(path, path[1:]+path[:1]))
    paths = [list(outline)]+[list(hole) for hole in holes]
    loops, sides, vertices = [], [], []
    for i, path in enumerate(paths):
        if (area(path) > 0.) != (i == 0):
            path.reverse()
        loops.append([Vector((x, y, 0.)) for x, y in path])
        off = len(vertices)
        vertices.extend(path)
        sides.extend((off+t, off+(t+1) % len(path)) for t in range(len(path)))
    f = tessellate_polygon(loops)
    if not isinstance(f[0][0], int):
        lut = {tuple(p): i for i, p in enumerate([x for path in loops for x in path])}
        f = [[lut[tuple(t)] for t in tri] for tri in f]
    n = len(vertices)
    vs = [(x, y, z) for z in [-.5*thickness, .5*thickness] for x, y in vertices]
    faces = [tuple(reversed(t)) for t in f] + [tuple(i+n for i in t) for t in f]
    faces += [(a, b, b+n, a+n) for a, b in sides]
    return mesh(parent, k, vs, faces, p, rot, edge, 28.)


def ellipse(x, y, rx, ry, n=32):
    return [(x+rx*cos(2.*pi*i/n), y+ry*sin(2.*pi*i/n)) for i in range(n)]


def relief(parent, k, p, scale, rot=(0, 0, 0)):
    x, y, z = scale
    n = 24
    verts = [(cos(a)*cos(b)*x, sin(a)*cos(b)*y, sin(b)*z)
             for b in np.linspace(-pi/2., pi/2., n+1)
             for a in np.arange(2*n)*pi/n]
    faces = []
    for i in range(n):
        for j in range(2*n):
            u, v = i*2*n+j, i*2*n+(j+1) % (2*n)
            faces.append((u, v, v+2*n, u+2*n))
    return mesh(parent, k, verts, faces, p, rot, smooth=True)
