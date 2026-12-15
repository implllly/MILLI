"""Independent clearance audit on the real fixture collision shapes and dual-arm hulls."""

from model_paths import model_path
from runtime_paths import native_name
import ctypes as ct
import itertools
from pathlib import Path
from xml.etree import ElementTree as ET

from scipy.spatial.transform import Rotation

from usbbay.bimanual import DATA

from .kinematics import SIDES, mj, np


def nums(v):
    return ' '.join(format(x, '.17g') for x in np.ravel(v))


def scene(v):
    d = mj.MjData(v)
    mj.mj_forward(v, d)
    src = DATA / 'dual.xml'
    xml = ET.parse(src)
    wr = xml.find('worldbody')
    asset = xml.find('asset')
    for elem in asset.iter('mesh'):
        if 'file' in elem.attrib:
            elem.set('file', model_path((DATA / elem.get('file')).resolve()))
    for elem in wr.iter('body'):
        name = elem.get('name')
        if 'link' in name and name != 'base_link':
            idx = int(name.split('link')[-1]) % 10
            if 1 <= idx <= 6:
                ET.SubElement(
                    elem,
                    'geom',
                    type='mesh',
                    mesh=name,
                    name='guard_' + name,
                    mass='0',
                    contype='1',
                    conaffinity='1',
                )
    ids = np.where((v.body_weldid[v.geom_bodyid] == 0) & ((v.geom_contype | v.geom_conaffinity) > 0))[0]
    pose = []
    original = {}
    for k in ids:
        body = v.body(int(v.geom_bodyid[k])).name
        if body.startswith(('left_link', 'right_link')):
            continue
        name = 's%d' % k
        original[name] = v.geom(k).name or name
        x = d.geom_xpos[k].copy()
        R = d.geom_xmat[k].reshape(3, 3).copy()
        typ = int(v.geom_type[k])
        g = ET.SubElement(
            wr, 'geom', name=name, pos=nums(x), quat=nums(np.roll(Rotation.from_matrix(R).as_quat(), 1))
        )
        if typ == 7:
            j = v.geom_dataid[k]
            a = v.mesh_vertadr[j]
            n = v.mesh_vertnum[j]
            vert = v.mesh_vert[a : a + n].copy()
            ET.SubElement(asset, 'mesh', name=name, vertex=nums(vert))
            g.set('mesh', name)
            g.set('type', 'mesh')
        else:
            g.set('type', {0: 'plane', 2: 'sphere', 3: 'capsule', 5: 'cylinder', 6: 'box'}[typ])
            g.set('size', nums(v.geom_size[k]))
        pose.append((k, name, x, R))
    new = mj.MjModel.from_xml_string(ET.tostring(xml.getroot(), encoding='unicode'))
    assert new.nq == 16
    u = mj.MjData(new)
    mj.mj_forward(new, u)
    # A mesh compiler may recenter and reorient vertices. Verify those changes cancel in world space.
    for k, name, x, R in pose:
        j = new.geom(name).id
        if v.geom_type[k] == 7:

            def world(mm, dd, idx):
                n = mm.geom_dataid[idx]
                off = mm.mesh_vertadr[n]
                count = mm.mesh_vertnum[n]
                return (
                    mm.mesh_vert[off : off + count] @ dd.geom_xmat[idx].reshape(3, 3).T
                    + dd.geom_xpos[idx]
                )

            np.testing.assert_allclose(world(v, d, k), world(new, u, j), rtol=0, atol=1.0e-7)
        else:
            np.testing.assert_allclose(u.geom_xpos[j], x, rtol=0, atol=1.0e-10)
    return new, original


def joint_groups(v):
    names = [v.geom(j).name for j in range(v.ngeom)]
    groups = {}
    for side in 'LR':
        a = [
            j
            for j in range(v.ngeom)
            if v.body(v.geom_bodyid[j]).name.startswith(SIDES[side] + '_link') and v.geom_contype[j]
        ]
        assert len(a) == 16, len(a)
        groups[side] = a
    return names, groups


def candidates(v, names, groups, side, scene):
    active = groups[side]
    other = groups['R' if side == 'L' else 'L']
    links = active[:6]
    jaws = active[6:]
    assert all(names[j].startswith('guard_') for j in links)
    # Ignore adjacent links and parts of the same jaw. Include remote links vs the wrist and fingers.
    body = [int(v.body(v.geom_bodyid[j]).name.split('link')[-1]) % 10 for j in active]
    selfpairs = [
        (a, b)
        for a, b in itertools.combinations(active, 2)
        if abs(min(body[active.index(a)], 7) - min(body[active.index(b)], 7)) >= 3
    ]
    fixed = [v.geom(k).id for k in scene]
    return {
        'fixture': list(itertools.product(links, fixed)),
        'jaw': list(itertools.product(jaws, fixed)),
        'other': list(itertools.product(active, other)),
        'self': selfpairs,
    }


def sweep(v, q, pairs):
    f = ct.CDLL(str(Path(__file__).with_name(native_name('clearance')).resolve())).sweep
    P = ct.c_void_p
    N = ct.c_int
    f.restype = N
    f.argtypes = [P, P, N, P, N, P, P, P]
    starts = np.cumsum([0] + [len(a) for a in pairs.values()], dtype=np.int32)
    table = np.ascontiguousarray(sum(pairs.values(), []), np.int32)
    out = np.empty((len(q), len(pairs), 3), np.float64)
    q = np.ascontiguousarray(q, np.float64)
    assert table.shape == (starts[-1], 2) and q.shape == (len(q), 16) and np.isfinite(q).all()
    d = mj.MjData(v)
    mj.mj_forward(v, d)
    n = f(
        v._address,
        d._address,
        len(q),
        q.ctypes.data,
        len(pairs),
        starts.ctypes.data,
        table.ctypes.data,
        out.ctypes.data,
    )
    assert n > 0 and np.isfinite(out).all() and out[:, :, 1:].min() >= 0
    # Full forward kinematics and unpruned, unrestricted geomDistance on each reported minimum.
    checks = []
    for k in sorted(set([0, len(q) // 2, len(q) - 1] + list(np.argmin(out[:, :, 0], axis=0)))):
        d.qpos[:] = q[k]
        mj.mj_forward(v, d)
        for j, items in enumerate(pairs.values()):
            dist, a, b = out[k, j]
            val = mj.mj_geomDistance(v, d, int(a), int(b), 2.0, None) * 1000.0
            assert abs(val - dist) < 2.0e-3, (k, j, val, dist, a, b)
            truth = min(mj.mj_geomDistance(v, d, x, y, 2.0, None) * 1000.0 for x, y in items)
            checks.append(abs(truth - dist))
            assert abs(truth - dist) < 2.0e-3, (k, j, dist, truth, a, b)
    return out, n, max(checks)


def summarize(model, objects, active, q):
    names, groups = joint_groups(model)
    pairs = candidates(model, names, groups, active, objects)
    rest = 'L' if active == 'R' else 'R'
    pairs['rest'] = list(itertools.product(groups[rest], [model.geom(n).id for n in objects]))
    out, n, delta = sweep(model, q, pairs)
    distance = {}
    for j, label in enumerate(pairs):
        i = int(np.argmin(out[:, j, 0]))
        mm, a, b = out[i, j]
        x, y = names[int(a)], names[int(b)]
        distance[label] = dict(mm=float(mm), sample=i, geoms=[x, objects.get(y, y)])
    return distance, delta
