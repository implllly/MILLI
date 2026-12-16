"""Pose of the workpiece tray and the workstation, in AC-One base coordinates.

Positive y points to the robot's left. Yaw is measured counterclockwise from
base x towards y, along the insertion direction. mm, degrees, and half-open
nonnegative integer RNG seeds. Layout never depends on a controller.
"""

import math
import numbers
from dataclasses import asdict, dataclass, replace

import numpy as np
from scipy.spatial.transform import Rotation

from ethernet.cell import Setup
from ethernet.roll import setup
from precisionbench.fixtures import USB_A, USB_C2, generate
from usbbay.workcell import CellSpec, FormedSpec

from .kinematics import SIDES, branches

TASKS = {
    'rj45': 'industrial.rj45.port5/v1',
    'usb_c': USB_C2,
    'usb_a': USB_A,
}
PREFIX = 'wp1~'
F = np.array([[0.0, 0.0, -1.0], [0.0, -1.0, 0.0], [-1.0, 0.0, 0.0]])


def valid_seed(seed):
    if isinstance(seed, bool) or not isinstance(seed, numbers.Integral) or not (0 <= seed < 2**32):
        raise ValueError('seed must be a uint32')
    return int(seed)


def fixed(x):
    if isinstance(x, bool) or not isinstance(x, numbers.Real) or not math.isfinite(x) or abs(x) > 1.0e4:
        raise ValueError('bad coordinate')
    return int(round(float(x) * 1000))


@dataclass(frozen=True)
class Placement:
    x: float
    y: float
    yaw: float
    feed_dx: float = 0.0
    feed_dy: float = 0.0
    backoff: float = 0.0

    def __post_init__(self):
        for key, val in asdict(self).items():
            object.__setattr__(self, key, fixed(val) / 1000.0)
        if not (112 <= self.x <= 696 and abs(self.y) <= 438.5 and -180 <= self.yaw <= 180):
            raise ValueError('outside the work mat or invalid yaw')
        if max(abs(self.feed_dx), abs(self.feed_dy)) > 24.0:
            raise ValueError('source shift exceeds the tray range')
        if not 0.0 <= self.backoff <= 100.0:
            raise ValueError('backoff must be in [0, 100] mm')


@dataclass(frozen=True)
class Mount:
    station: str
    placement: Placement
    seed: int
    side: str
    tail: bool
    pitch: float
    branch: tuple
    entry: float = 0.0

    @property
    def layout(self):
        p = self.placement
        digits = ''.join('p' if i == 1 else 'm' for i in self.branch)
        values = (
            self.station,
            fixed(p.x),
            fixed(p.y),
            fixed(p.yaw),
            fixed(p.feed_dx),
            fixed(p.feed_dy),
            fixed(p.backoff),
            self.seed,
            self.side,
            int(self.tail),
            fixed(self.pitch),
            digits,
        )
        suffix = ('~' + str(fixed(self.entry))) if self.entry else ''
        return PREFIX + '~'.join(map(str, values)) + suffix

    @property
    def cameras(self):
        from robot_views import AC_VIEWS
        return AC_VIEWS


def parse(layout):
    if not isinstance(layout, str) or not layout.startswith(PREFIX) or len(layout) > 100:
        raise ValueError('invalid placement id')
    station, x, y, yaw, dx, dy, backoff, seed, side, tail, pitch, digits, *extra = layout[
        len(PREFIX) :
    ].split('~')
    p = Placement(
        int(x) / 1000.0,
        int(y) / 1000.0,
        int(yaw) / 1000.0,
        int(dx) / 1000.0,
        int(dy) / 1000.0,
        int(backoff) / 1000.0,
    )
    b = tuple({'p': 1, 'm': -1}.get(c, 0) for c in digits)
    if station not in TASKS or side not in SIDES or len(b) != 3 or 0 in b or abs(int(pitch)) > 25000:
        raise ValueError('invalid placement fields')
    entry = int(extra[0]) / 1000.0 if extra else 0.0
    if len(extra) > 1 or entry not in (-32.0, 0.0, 32.0) or (entry and p.backoff <= 0.0):
        raise ValueError('invalid staging offset')
    t = Mount(station, p, valid_seed(int(seed)), side, bool(int(tail)), int(pitch) / 1000.0, b, entry)
    if t.layout != layout:
        raise ValueError('noncanonical placement id')
    return t


def check_protocol(layout, arm, task, protocol):
    t = parse(layout)
    if arm != 'ac' or TASKS[t.station] != task or protocol.start != 'feed':
        raise ValueError('use AC-One at the matching station, from its feeder')
    if set(protocol.cameras) - set(t.cameras):
        raise ValueError('unmounted camera for this placement')
    if protocol.command == 'policy_local':
        raise ValueError('no scripted handoff for these layouts')


def check_seed(layout, seed):
    expected = parse(layout).seed
    if seed is not None and valid_seed(seed) != expected:
        raise ValueError(
            'this layout is bound to its seed. Call workpose.make for a new layout and camera contract'
        )
    return expected


def attitude(frame, pitch, tail):
    pitch_R = Rotation.from_euler('y', -pitch, degrees=True).as_matrix()
    face = np.diag([-1.0, -1.0, 1.0]) if tail else np.eye(3)
    return frame @ pitch_R @ face @ F


def initial_q(p_mm, R, side, branch):
    for b in branches(p_mm[None, :] * 1.0e-3, R[None, :, :], side):
        if tuple(b['branch']) == branch and b['valid'][0]:
            return b['q'][0]
    raise ValueError('unavailable inverse-kinematics branch')


@dataclass(frozen=True)
class Network(Setup):
    side: str = 'R'
    entry: float = 0.0
    backoff: float = 0.0
    branch: tuple = (1, 1, -1)

    def workpose_q(self, tcp):
        return initial_q(
            tcp + self.H @ ready_shift(self),
            attitude(self.H, self.beta, self.flip),
            self.side,
            self.branch,
        )


def ready_shift(c):
    return np.array([-c.backoff, c.entry, 0.72 * c.backoff])


class USBMount:
    def approach(self, above):
        return self.source() + [0.0, 0.0, above] + ready_shift(self)

    def joints(self, xyz, gap):
        q = initial_q(self.tcp(xyz), attitude(self.R, self.pitch, not self.flip), self.hand, self.branch)
        return np.r_[q, gap * 0.0005, gap * 0.0005]


@dataclass(frozen=True)
class Host(USBMount, CellSpec):
    entry: float = 0.0
    backoff: float = 0.0
    pitch: float = 0.0
    branch: tuple = (1, 1, -1)


@dataclass(frozen=True)
class TypeC(USBMount, FormedSpec):
    entry: float = 0.0
    backoff: float = 0.0
    pitch: float = 0.0
    branch: tuple = (1, 1, -1)


def network(base, t):
    if t.station != 'rj45' or base.k != 'ac':
        raise ValueError('mismatched network task')
    p = t.placement
    return replace(
        Network(**asdict(base)),
        angle=p.yaw,
        cx=p.x,
        cy=p.y,
        reach=336.0,
        backoff=p.backoff,
        entry=t.entry,
        length=base.length - p.feed_dx,
        lateral=base.lateral + p.feed_dy,
        beta=t.pitch,
        flip=t.tail,
        side=t.side,
        branch=t.branch,
    )


def usb(base, t):
    if t.station != 'usb_' + base.item:
        raise ValueError('mismatched USB task')
    p = t.placement
    cls = Host if base.item == 'a' else TypeC
    return replace(
        cls(**asdict(base)),
        angle=p.yaw,
        X=p.x,
        Y=p.y,
        hand=t.side,
        backoff=p.backoff,
        entry=t.entry,
        span=base.span + p.feed_dx,
        bias=base.bias + p.feed_dy,
        flip=int(not t.tail),
        pitch=t.pitch,
        branch=t.branch,
    )


def fixture(station, placement, seed, entry=0.0):
    """Only the scene geometry. The dummy hand fields never enter pose selection."""
    t = Mount(station, placement, seed, 'R', True, 0.0, (1, 1, -1), entry)
    if station == 'rj45':
        return network(setup('ac', step_us=25, cord=14, pad=1), t)
    return usb(generate(TASKS[station], 'full', 'fixture', 'nominal', seed), t)
