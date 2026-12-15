"""Attach only the native visual meshes from the moving open arm. Runs inside Blender."""


def attach(G):
    np, paint, cfg, folder = (G[n] for n in ('np', 'paint', 'cfg', 'folder'))
    mesh, block, link, Matrix, plate, transform = (
        G[n] for n in ('mesh', 'block', 'link', 'Matrix', 'plate', 'transform')
    )
    coats = {}

    def finish(g):
        key = g['mat'] + str(g['rgba'])
        if key not in coats:
            c = np.clip(np.array(g['rgba'][:3], float), 0.0, 1.0)
            neutral = np.ptp(c) < 0.09
            base = (
                np.clip(c**1.93 * 0.76 + 0.011, 0.018, 0.71) * [0.966, 0.981, 1.0]
                if neutral
                else c**2.06 * 0.91 + 0.008
            )
            dark = base.mean() < 0.14
            coats[key] = paint(
                cfg['carrier'] + ' | ' + g['mat'],
                tuple(base),
                0.39 if dark else 0.345,
                0.49 if dark else 0.12,
                10,
                (0.35, 0.65, 1),
                0.017,
                False,
            )
        return coats[key]

    with np.load(folder / 'shape.npz') as assets:
        for g in cfg['moving_links']:
            parent = g['body']
            name = g.get('name') or parent
            mat = finish(g)
            if g['kind'] == 7:
                j = g['mesh']
                o = mesh(name, assets['v%d' % j].tolist(), assets['f%d' % j].tolist(), mat)
                if hasattr(o.data, 'set_sharp_from_angle'):
                    o.data.polygons.foreach_set(
                        'use_smooth', np.ones(len(o.data.polygons), dtype=np.bool_)
                    )
                    o.data.set_sharp_from_angle(angle=0.56)
                elif hasattr(o.data, 'use_auto_smooth'):
                    o.data.polygons.foreach_set('use_smooth', np.ones(len(o.data.polygons), dtype=np.bool_))
                    o.data.use_auto_smooth = True
                    o.data.auto_smooth_angle = 0.56
            elif g['kind'] == 6:
                o = block(name, g['sz'], mat, 0.13)
            else:
                raise ValueError('unmapped native visual ' + str(g['kind']))
            link(o, parent, Matrix(g['T']))
    for name, xyz, size in cfg['flange']:
        o = block(name, [q * 0.5 for q in size], plate, 0.85)
        link(o, None, transform(xyz))
