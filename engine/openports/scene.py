"""Mount the existing PCB or acquisition instrument on an unmodified Menagerie gripper.

Lengths for assembly are mm. MuJoCo uses SI throughout. The arm has its original
finger linkage. The plug and cable are never welded to anything.
"""

from dataclasses import replace
import numpy as np
import mujoco as mj

from ethernet.arms import BASE, Robot, make_root, compile_root, mount_plate
from engine.milli_robots.rig import FIXED, onboard_for
from ethernet.mechanics import body, mm, node
from usbbay.components import (
    Build,
    Model,
    BOARD,
    OTHER,
    ROBOT,
    WIRE,
    LATCH,
    RIDGE,
    MALE,
    LEAF,
    INSERT,
    PLASTIC,
    OUTER,
    LAND,
    GROUND,
)
from usbbay.workcell import Live, FormedSpec, fixtures, instrument, typec, typea, spring_stop, attach

from workpose.design import fixture, Placement, valid_seed

ARMS = ('l5', 'piper', 'panda')
LINKS = {key: 'wrist' for key in ARMS}
USBS = ('usb_c', 'usb_a')
ARM_MASK = BOARD | OTHER | WIRE | LATCH | RIDGE | MALE | LEAF | INSERT | PLASTIC | OUTER | LAND | GROUND


def tray(name, seed, *, profile='common'):
    """The randomization is defined once for all embodiments, including AC-One."""
    if name not in USBS:
        raise ValueError('USB station')
    seed = valid_seed(seed)
    if profile == 'common':
        from workpose import sample

        return sample(name, seed)
    if profile != 'offset':
        raise ValueError('use common or offset profile')
    rng = np.random.default_rng(np.random.SeedSequence([77901, USBS.index(name), seed]))
    return Placement(
        410 + rng.uniform(-8, 8),
        52 + rng.uniform(-11, 11),
        59 + rng.uniform(-5, 5),
        rng.uniform(-4, 4),
        rng.uniform(-4, 4),
        rng.uniform(31, 40),
    )


def config(name, placement, seed, precision='full'):
    if name not in USBS or precision not in ('full', 'convergence'):
        raise ValueError('use USB-C v2 / USB-A v1, full resolution or convergence')
    c = fixture(name, placement, seed)
    return replace(c, step_us=c.step_us * (1.0 if precision == 'full' else 0.5))


def flange(k):
    # Rigid, bolted support below each base, also handed to the renderer.
    if k == 'panda':
        # The larger pedestal extends past the rear edge of the A/C worktop.
        return [('extension', [-174.5, BASE[k][1], -12.5], [161.0, 306.0, 25.0])]
    return [mount_plate(k)]


def carrier(k, dt):
    doc, spec, home = make_root(k, dt, base=BASE[k])
    for i, g in enumerate(doc.findall('.//worldbody//geom')):
        kind = g.get('class', '')
        if kind == 'visual' or g.get('group') == '2':
            continue
        if g.get('group') == '3' and g.get('contype') == str(FIXED):
            # A fixed mast and riser are obstacles even though the base is welded.
            g.attrib.update(contype=str(BOARD), conaffinity=str(ROBOT | WIRE | MALE))
            continue
        if g.get('group') != '3' and not kind.startswith(('collision', 'fingertip_pad_collision')):
            raise ValueError('unrecognized collision class ' + str(kind))
        g.attrib.update(contype=str(ROBOT), conaffinity=str(ARM_MASK | ROBOT))
        if not g.get('name'):
            g.set('name', f'{k}_collision_{i:03d}')
    return doc, spec, home


def populate(doc, c):
    """Use the original connector/fixture functions including every metal leaf and spring."""
    a = Model(
        Build(part=c.item, step_us=c.step_us, continuous=True, latch_n_mm=c.latch, tau_us=c.tau),
        root=doc,
    )
    a.formed = isinstance(c, FormedSpec)
    if c.item == 'c':
        fixtures(a, c.span, c.bias)
        for key, vec in [('target', [0.0, 0.0, 0.0]), ('feed', c.source())]:
            part = a.w.find(f"body[@name='{key}']")
            part.set('pos', ' '.join(map(str, mm(c.world(vec)))))
            part.set('euler', '0 0 ' + str(np.deg2rad(c.angle)))
    else:
        instrument(a, c)
    spring_stop(a.w.find("body[@name='target']"), c)
    plug = body(a.w, 'plug', c.world(c.source() + [0.0, 0.0, 0.006]), (0, 0, np.deg2rad(c.angle)))
    node(plug, 'freejoint', name='plug_free')
    (typec if c.item == 'c' else typea).plug(a, plug)
    if c.invert:
        raise ValueError('nominal connector roll required')
    rope = attach(a, plug, c.cord, c.factor, -7.35 if c.item == 'a' else 0.0)
    return a, rope


class Single(Live):
    """USB workcell with a mounted single-arm rig."""

    def __init__(self, arm, c):
        if arm not in ARMS:
            raise ValueError('expected an open manipulator')
        self.arm, self.c = arm, c
        doc, spec, home = carrier(arm, c.step_us * 1.0e-6)
        if hasattr(self, 'extra_geometries'):
            self.detail = self.extra_geometries(doc, arm)
        a, self.rope = populate(doc, c)
        for name, center, size in flange(arm):
            a.box(
                a.w,
                name,
                np.subtract(center, np.multiply(0.5, size)),
                np.add(center, np.multiply(0.5, size)),
                BOARD,
                ROBOT | WIRE | MALE,
                0.5,
            )
        m = self.m = compile_root(doc)
        m.opt.impratio = c.ratio
        self.cameras = ('head', LINKS[arm])
        assert len(self.cameras) == m.ncam and all(m.camera(k).bodyid.item() > 0 for k in self.cameras)
        self.onboard = onboard_for(m, arm)
        self.r = Robot(arm, m, spec, home)
        self.tip = 'right_tcp'
        n = self.n = spec.n
        self.active = slice(0, n + 2)
        self.names = [m.geom(i).name for i in range(m.ngeom)]
        self.j = m.joint('plug_free').qposadr.item()
        assert m.nu == n + 2 and m.neq == 1 and m.eq_type[0] == mj.mjtEq.mjEQ_JOINT
        assert set([int(m.eq_obj1id[0]), int(m.eq_obj2id[0])]) == {n, n + 1}
        assert np.array_equal(m.actuator_trnid[:n, 0], np.arange(n))
        assert self.j >= n + 2 and m.joint('plug_free').type.item() == mj.mjtJoint.mjJNT_FREE
        self.R, self.origin = c.R, c.origin
        self.bitcount = 4 if c.item == 'a' else 16
        self.d = mj.MjData(m)
        self.ready = None
        self.d.qpos[: n + 2] = self.r.joints(home, 27.0)
        mj.mj_forward(m, self.d)
        self.grips = self.pad_groups()

    def pad_groups(self):
        """Only the two distal surfaces count as a grasp. No palm, shank or wrist may score."""
        m = self.m
        groups = []
        for finger in self.r.spec.fingers:
            ids = [int(i) for i in self.r.pads if m.geom_bodyid[i] == m.body(finger).id]
            if self.arm == 'panda':
                assert len(ids) == 6 and m.geom_type[ids[0]] == 7
                groups.append(ids[1:])
            else:
                assert len(ids) == 2 and np.all(m.geom_type[ids] == 6)
                groups.append(ids[:1])
        return groups

    def reset(self):
        if self.ready is None:
            raise RuntimeError('select a hand pose before simulation')
        m, d = self.m, self.d
        q, gap = self.ready
        mj.mj_resetData(m, d)
        d.qpos[: self.n + 2] = self.r.joints(q, gap)
        self.r.command(d, q, gap)
        if not np.all((d.ctrl >= m.actuator_ctrlrange[:, 0]) & (d.ctrl <= m.actuator_ctrlrange[:, 1])):
            raise ValueError('drive limits at reset')
        mj.mj_forward(m, d)
