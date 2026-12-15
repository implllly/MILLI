"""Screen printing and stock textures fixed in workshop coordinates.

A dry surface pass within the Cycles worker. No target, seed, robot poses or
evaluation data are inputs. The planar markings have no collision volume.
"""


def compound(material):
    """Spatial colour variation of the rubber. Object coordinates are mm."""
    nt = material.node_tree
    shader = nt.nodes['Principled BSDF']
    xyz = nt.nodes.new('ShaderNodeTexCoord').outputs['Object']

    def noise(freq, layers, distortion):
        tex = nt.nodes.new('ShaderNodeTexNoise')
        tex.inputs['Scale'].default_value = freq
        tex.inputs['Detail'].default_value = layers
        tex.inputs['Distortion'].default_value = distortion
        tex.inputs['Roughness'].default_value = 0.65
        nt.links.new(xyz, tex.inputs['Vector'])
        return tex.outputs['Fac']

    def blend(a, b, weight):
        op = nt.nodes.new('ShaderNodeMixRGB')
        op.inputs[0].default_value = weight
        nt.links.new(a, op.inputs[1])
        nt.links.new(b, op.inputs[2])
        return op.outputs[0]

    # Vary only reflectance, keeping the original anti-static texture normals.
    field = blend(noise(0.021, 6.0, 0.44), noise(0.28, 3.0, 0.08), 0.39)
    field = blend(field, noise(1.78, 4.0, 0.09), 0.20)
    band = nt.nodes.new('ShaderNodeValToRGB')
    nt.links.new(field, band.inputs[0])
    lo, hi = band.color_ramp.elements
    lo.position = 0.24
    hi.position = 0.76
    lo.color = (0.015, 0.056, 0.050, 1.0)
    hi.color = (0.061, 0.137, 0.132, 1.0)
    nt.links.new(band.outputs[0], shader.inputs['Base Color'])


def printed(G):
    compound(G['felt'])
    layer = G['plain']('Worn polymer ink', (0.143, 0.221, 0.207), 0.683, 0.01)
    hint = G['plain']('Screened crosses', (0.070, 0.135, 0.128), 0.69, 0.008)
    dark = G['plain']('Conductive trim', (0.020, 0.058, 0.055), 0.592, 0.024)
    warn = G['plain']('Amber caution print', (0.432, 0.283, 0.074), 0.595, 0.014)
    mesh = G['mesh']
    world = G['I']

    def batch(ink, widths, label, z=2.002):
        vertices = []
        faces = []
        for x, y, w, h in widths:
            k = len(vertices)
            u, v = 0.5 * w, 0.5 * h
            vertices.extend([(x - u, y - v, z), (x + u, y - v, z), (x + u, y + v, z), (x - u, y + v, z)])
            faces.append((k, k + 1, k + 2, k + 3))
        return mesh(label, vertices, faces, ink)

    def legend(x, y, t, size, material):
        return G['tag'](world, t, (x, y, 2.004), size, material, 'top')

    # Edge rule for the board rework area. Never follows the task fixtures.
    rule = []
    for i in range(501):
        length = 6.6 if i % 10 == 0 else 4.4 if i % 5 == 0 else 2.65
        rule.append((224 + length / 2, 250 - i, length, 0.30 if i % 5 == 0 else 0.16))
        if not i % 50:
            legend(218.3, 250 - i, str(i), 4.18, layer)
    rule.extend([(224, 0, 0.34, 501), (233, 0, 0.20, 501)])
    batch(layer, rule, 'Metric edge rule')
    legend(218.3, 263, 'mm', 4.2, layer)
    # Five-centimetre registration crosses.
    cross = []
    for i in range(8):
        for j in range(-5, 6):
            x, y = 255.0 + 50 * i, 50 * j
            cross.extend([(x, y, 0.24, 4.8), (x - 1.26, y, 2.28, 0.24), (x + 1.26, y, 2.28, 0.24)])
    batch(hint, cross, 'Registration screen')
    marks = []
    for j in [-1, 1]:
        marks.extend([(445, j * 277, 414, 0.55), (618, j * 268, 0.55, 18), (246, j * 268, 0.55, 18)])
    batch(layer, marks, 'Perimeter rule')
    batch(
        dark,
        [(202, 0, 2.2, 801), (656, 0, 1.75, 801), (404, 405, 542, 1.75), (404, -405, 542, 1.75)],
        'Conductive border',
    )
    # A permanent warning near the far, left edge of the mat.
    v = [(578.0, 236.0, 2.002), (578.0, 210.0, 2.002), (600.0, 223.0, 2.002)]
    tri = mesh('Static warning', v, [(0, 1, 2)], warn)
    legend(586.1, 223.0, '!', 13.0, dark)
    legend(593.0, 161.5, 'ESD PROTECTED AREA', 6.5, layer)
    legend(583.6, 161.5, 'GROUND BEFORE HANDLING', 4.05, layer)
    for x in [302.0, 552.0]:
        for y in [-390.0, 390.0]:
            legend(x, y, 'EPA', 6.0, hint)
    return tri
