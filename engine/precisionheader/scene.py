"""Unconstrained header, a board with six open polygonal barrels and a separately turned tray."""

from engine.milli_robots.rig import onboard_for
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation

from ethernet.arms import Robot, compile_root
from ethernet.mechanics import Structure, body, node
from usbbay.station import robot as dual, solve
from throughhole.model import target, feed, part, BOARD, ALL, REACH, mountings, vector
from workpose.kinematics import SIDES
from robot_views import AC_VIEWS
from openports.scene import carrier, flange, LINKS
from .design import ARMS, setup
from .post import orient
from .tool import AC_FRAME, MASK, mount_open, TOOL


def pieces(doc, c, arm):
    a = Structure(c.step, root=doc, stiff=c.metal_tau)
    doc.find('option').attrib.update(
        iterations='70', impratio=str(c.ratio), ccd_tolerance='3.e-11', tolerance='1.e-10'
    )
    for g in doc.findall('.//worldbody//geom'):
        if g.get('group') == '3' and (g.get('contype') == str(BOARD) or g.get('name') == 'head_housing_collision'):
            g.attrib.update(contype=str(BOARD), conaffinity=str(ALL))
        elif g.get('contype') == str(TOOL):
            g.set('conaffinity', str(MASK | (TOOL if arm != 'ac' else 0)))
    # Exactly the same board and carrier shapes for every embodiment.
    target(a, c, body(a.w, 'board', c.at, (0.0, 0.0, np.deg2rad(c.angle))))
    feed(a, c, body(a.w, 'magazine', c.world(c.src), (0.0, 0.0, np.deg2rad(c.magazine))))
    a.box(a.w, 'mat', [112, -438.5, 0], [696, 438.5, 2], BOARD, ALL, 0.61)
    a.box(a.w, 'desk', [-94, -676, -25], [891, 710, 0], BOARD, ALL, 0.47)
    if arm != 'ac':
        for name, center, size in flange(arm):
            a.box(
                a.w,
                name,
                np.subtract(center, np.multiply(0.5, size)),
                np.add(center, np.multiply(0.5, size)),
                BOARD,
                TOOL,
                0.5,
            )
    start = c.world(c.src + vector(0.008))
    h = body(a.w, 'header', start, (0.0, 0.0, np.deg2rad(c.magazine)))
    node(h, 'freejoint', name='component')
    part(a, c, h)
    return doc


class Header:
    def __init__(self, layout, arm, side, variant='nominal', precision='full'):
        if arm not in ARMS or side not in (('L', 'R') if arm == 'ac' else ('S',)):
            raise ValueError('invalid hand')
        c = self.c = setup(layout, side if arm == 'ac' else 'L', variant, precision)
        self.arm = arm
        self.side = side
        self.layout = layout
        self.R = c.R
        self.origin = c.at
        self.dbl = arm == 'ac'
        self.ready = None
        self.profile = None
        self.tip = 'blade_center'
        if self.dbl:
            doc = dual()
            mountings(doc, side, c)
            self.a = j = 0 if side == 'L' else 8
            self.active = slice(j, j + 8)
            self.rest = slice(8 - j, 16 - j)
            # Keep the idle wrist outside the centred PCB and tray, with the factory gripper open.
            self.stowed = solve(
                [254.0, -320.0 if side == 'L' else 320.0, 129.0], 'R' if side == 'L' else 'L', 0.0, 28.0
            )
            self.qd = slice(j, j + 6)
            self.qjaw = slice(j + 6, j + 8)
            self.fingers = ('left_link7', 'left_link8') if not j else ('right_link17', 'right_link18')
            self.wrist = 'left_link6' if not j else 'right_link16'
            self.n = 6
            self.cameras = AC_VIEWS
            self.active_wrist = SIDES[side] + '_wrist'
            self.C = AC_FRAME
            self.depth = REACH
            self.stock = np.array([0.15297, 0.001786, 0.0])
            self.local_point = self.stock - self.C.T[:, 2] * self.depth * 0.001
        else:
            doc, spec, home = carrier(arm, c.step * 1e-6)
            if doc.find(".//geom[@name='head_housing_collision']") is None:
                orient(doc, arm)
            self.profile = p = mount_open(doc, arm, c)
            self.a = 0
            self.active = slice(0, spec.n + 2)
            self.qd = slice(0, spec.n)
            self.qjaw = slice(spec.n, spec.n + 2)
            self.n = spec.n
            self.wrist = spec.wrist
            self.fingers = spec.fingers
            self.cameras = ('head', LINKS[arm])
            self.active_wrist = LINKS[arm]
            self.C = p.wrist
            self.depth = p.depth
            self.stock = np.array(spec.tcp)
            self.local_point = p.local
        wrist = doc.find(".//body[@name='%s']" % self.wrist)
        node(wrist, 'site', name=self.tip, pos=self.local_point, size='.0001', rgba='0 0 0 0')
        self.m = m = compile_root(pieces(doc, c, arm))
        self.onboard = onboard_for(m, arm)
        self.d = mj.MjData(m)
        if not self.dbl:
            self.r = r = Robot(arm, m, spec, home)
            r.local = self.local_point.copy()
            assert m.nu == self.n + 2 and m.neq == 1 and m.eq_type[0] == mj.mjtEq.mjEQ_JOINT
            assert set([int(m.eq_obj1id[0]), int(m.eq_obj2id[0])]) == {self.n, self.n + 1}
            assert np.array_equal(m.actuator_trnid[: self.n, 0], np.arange(self.n))
        else:
            assert m.neq == 0 and m.nu == 16
        self.names = [m.geom(i).name for i in range(m.ngeom)]
        # A separate ray mask for the real board, the loose part and the supply nest.
        fixture = (m.geom_contype != 0) & (m.geom_contype != TOOL) & (m.geom_group != 2)
        m.geom_group[fixture & (m.geom_bodyid != m.cam_bodyid[m.camera('head').id])] = 4
        self.j = m.joint('component').qposadr.item()
        assert self.j + 7 == m.nq and m.body_gravcomp[m.body('header').id] == 0.0
        assert self.j == (16 if self.dbl else self.n + 2)
        assert m.joint('component').type.item() == mj.mjtJoint.mjJNT_FREE
        assert all(m.camera(k).bodyid.item() > 0 for k in self.cameras)
        assert sum(n.startswith('barrel') for n in self.names) == 6 * c.sides
        self.pads = [m.geom('grip%d' % i).id for i in [0, 1]]
        assert all(m.geom_contype[i] == TOOL for i in self.pads)
        self.tool_ids = [m.body('blade%d' % i).id for i in [0, 1]]
        self.finger_ids = [m.body(f).id for f in self.fingers]
        self.tool_geoms = np.flatnonzero(np.isin(m.geom_bodyid, self.tool_ids))
        assert len(self.tool_geoms) == 8
        self.pad_map = {g: i for i, g in enumerate(self.pads)}

    def poses(self, q, gaps):
        if q.shape != (len(gaps), self.n):
            raise ValueError('joint dimensions')
        poses = np.tile(self.m.qpos0, (len(q), 1))
        poses[:, self.qd] = q
        if self.dbl:
            poses[:, self.rest] = self.stowed
            poses[:, self.qjaw] = np.asarray(gaps)[:, None] * 0.0005
        else:
            t = (np.asarray(gaps) * 0.001 - self.r.spec.bias) * 0.5
            poses[:, self.qjaw] = np.c_[t, t * self.r.spec.sign]
        return np.ascontiguousarray(poses, dtype=np.float64)

    def drive(self, d, q, gap):
        if self.dbl:
            d.ctrl[self.active] = np.r_[q, gap * 0.0005, gap * 0.0005]
        else:
            self.r.command(d, q, gap)

    def reset(self):
        if self.ready is None:
            raise RuntimeError('choose an open start first')
        q, gap = self.ready
        d = self.d
        m = self.m
        mj.mj_resetData(m, d)
        d.qpos[:] = self.poses(q[None, :], [gap])[0]
        if self.dbl:
            d.ctrl[self.rest] = d.qpos[self.rest]
        self.drive(d, q, gap)
        if np.any(d.ctrl < m.actuator_ctrlrange[:, 0]) or np.any(d.ctrl > m.actuator_ctrlrange[:, 1]):
            raise ArithmeticError('control exceeds native stroke')
        mj.mj_forward(m, d)

    def pose(self):
        p = self.d.qpos[self.j :]
        return self.R.T @ (p[:3] * 1e3 - self.c.at), self.R.T @ Rotation.from_quat(
            np.roll(p[3:], -1)
        ).as_matrix()

    def local(self):
        # Public TCP is the point between the two narrow faces, not the factory wrist.
        return self.R.T @ (self.d.site(self.tip).xpos * 1e3 - self.c.at) - vector(1.27)

    def contacts(self):
        return [
            (self.names[a], self.names[b], float(-1e6 * dist))
            for (a, b), dist in zip(self.d.contact.geom, self.d.contact.dist)
        ]
