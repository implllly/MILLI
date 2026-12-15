"""Mount the existing PCB or acquisition instrument on an unmodified Menagerie gripper.

Lengths for assembly are mm. MuJoCo uses SI throughout. The arm has its original
finger linkage. The plug and cable are never welded to anything.
"""

from dataclasses import replace
import numpy as np
import mujoco as mj

from ethernet.arms import Robot, make_root, compile_root
from ethernet.cell import Setup
from ethernet import panda_sensor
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
LINKS = {'panda': 'hand_camera', 'piper': 'robotwin_wrist', 'l5': 'wrist_cam'}
USBS = ('usb_c', 'usb_a')
# Same base datums and optical mounts as the network workstation.
BASE = {'l5': (5.0, -60.0, 5.0), 'piper': (32.0, -72.0, 45.0), 'panda': (-103.0, -50.0, 0.0)}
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
    x, y, z = BASE[k]
    if k == 'panda':
        # The larger pedestal extends past the rear edge of the A/C worktop.
        return [('extension', [-174.5, y, -12.5], [161.0, 306.0, 25.0])]
    return [('base_mount', [x, y, z / 2.0], [169.0, 169.0, z])]


def carrier(k, dt):
    doc, spec, home = make_root(k, dt, base=BASE[k], head=Setup(k=k).mast())
    if k == 'panda':
        panda_sensor.attach(doc, spec.wrist)
    for i, g in enumerate(doc.findall('.//worldbody//geom')):
        kind = g.get('class')
        if kind == 'visual':
            continue
        if kind != 'collision' and not kind.startswith('fingertip_pad_collision'):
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


def drive(m, k, r, c):
    """Velocity damping and simulated position gains from the open-body RJ45 profile.
    Keep the actuator force limits, masses, coupling, original jaw shapes and stroke.
    Contact properties on fingers use the same specification as the AC-One USB cell.
    """
    n = r.n
    kp = np.array(
        [1350, 1700, 1250, 360, 235, 160] if n == 6 else [4500, 4500, 3500, 3500, 2000, 2000, 2000]
    )
    kv = np.array([28, 32, 23, 5.5, 4.0, 2.5] if n == 6 else [92, 105, 76, 62, 36, 34, 31])
    m.dof_frictionloss[:n] = 0.0
    m.actuator_gainprm[:n, 0] = kp
    m.actuator_biasprm[:n, 1] = -kp
    m.actuator_biasprm[:n, 2] = -kv
    scale = 0.04 / 255 if k == 'panda' else 1.0
    m.actuator_gainprm[-1, 0] = 3200.0 * scale
    m.actuator_biasprm[-1, 1] = -3200.0
    m.actuator_biasprm[-1, 2] = -32.0
    m.eq_solref[:, 0] = max(0.00028, 2.2 * m.opt.timestep)
    m.eq_solimp[:, :3] = [0.999, 0.9999, 0.000015]
    pad = r.pads
    m.geom_solref[pad] = [c.padtau, c.damping]
    m.geom_solimp[pad, :3] = [c.padimp, 0.9995, 0.00003]
    m.geom_friction[pad, 0] = c.friction
    m.geom_friction[pad, 1] = 0.0013
    m.geom_condim[pad] = 4


class Single(Live):
    """USB workcell with one native robot and its single finger actuator."""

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
        if arm == 'panda':
            panda_sensor.verify(m)
        self.r = Robot(arm, m, spec, home)
        self.tip = 'grasp_center'
        n = self.n = spec.n
        self.active = slice(0, n + 1)
        self.names = [m.geom(i).name for i in range(m.ngeom)]
        self.j = m.joint('plug_free').qposadr.item()
        assert m.nu == n + 1 and m.neq == 1 and m.eq_type[0] == mj.mjtEq.mjEQ_JOINT
        assert set([int(m.eq_obj1id[0]), int(m.eq_obj2id[0])]) == {n, n + 1}
        assert np.array_equal(m.actuator_trnid[:n, 0], np.arange(n))
        assert self.j >= n + 2 and m.joint('plug_free').type.item() == mj.mjtJoint.mjJNT_FREE
        self.R, self.origin = c.R, c.origin
        self.bitcount = 4 if c.item == 'a' else 16
        drive(m, arm, self.r, c)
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
