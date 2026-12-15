"""Board and magazine vary independently, before selecting the robot or hand.

Lengths in the cell authoring API use millimetres. Positive y is robot left.
Only public SI commands are used by the actual controller interface.
"""

from dataclasses import asdict, dataclass
import math
import numpy as np

from throughhole.model import Config, R3, WIDTH
from workpose.design import fixed, valid_seed

ARMS = ('ac', 'l5', 'piper', 'panda')
DIAMETERS = {'limit': 0.91, 'tight': 0.93, 'nominal': 0.95, 'roomy': 1.01}
FAULTS = {'missing': {'miss': 4}, 'bent': {'bend': 4, 'bend_mm': 0.20}}
DT = {'full': 25.0, 'convergence': 12.5}
PFX = 'thp1~'


def footprint(origin, yaw, half):
    coords = np.array([[-1, -1], [-1, 1], [1, 1], [1, -1]]) * half
    return coords @ R3(yaw)[:2, :2].T + origin


def separation(a, b):
    # Positive iff a separating axis exists. A lower bound on horizontal clearance.
    edges = np.r_[np.diff(a, axis=0)[:2], np.diff(b, axis=0)[:2]]
    normals = edges[:, ::-1] * [1.0, -1.0]
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    p, q = normals @ a.T, normals @ b.T
    return float(max((p.min(1) - q.max(1)).max(), (q.min(1) - p.max(1)).max()))


@dataclass(frozen=True)
class Layout:
    x: float
    y: float
    yaw: float
    tray_x: float
    tray_y: float
    tray_yaw: float
    radius: float = 36.0

    def __post_init__(self):
        for key, value in asdict(self).items():
            object.__setattr__(self, key, fixed(value) / 1000.0)
        if max(abs(self.yaw), abs(self.tray_yaw)) > 180.0 or not 18.0 <= self.radius <= 70.0:
            raise ValueError('angle or radius out of range')
        a, b = self.bases()
        v = np.r_[a, b]
        if np.any(v.min(0) < [114.0, -436.5]) or np.any(v.max(0) > [694.0, 436.5]):
            raise ValueError('fixtures must stand on the ESD mat')
        if separation(a, b) < 4.0:
            raise ValueError('the two fixtures need independent footprints')
        if np.linalg.norm([self.x - self.tray_x, self.y - self.tray_y]) > 300.0:
            raise ValueError('transfer exceeds the tray work area')

    def bases(self):
        origin = np.array([self.x, self.y]) - 31.0 * R3(self.yaw)[:2, 0]
        return footprint(origin, self.yaw, [51.0, 43.0]), footprint(
            [self.tray_x, self.tray_y], self.tray_yaw, [23.5, 20.5]
        )

    @property
    def correction(self):
        """An unkeyed part has the same fit after 180 degrees."""
        return (self.yaw - self.tray_yaw + 90.0) % 180.0 - 90.0

    def code(self, arm, seed):
        if arm not in ARMS:
            raise ValueError('unknown carrier')
        return PFX + '~'.join(map(str, (arm, valid_seed(seed), *map(fixed, asdict(self).values()))))


def parse(layout, arm):
    if not isinstance(layout, str) or len(layout) > 116 or not layout.startswith(PFX):
        raise ValueError('expected a precision header placement')
    body, num, *data = layout[len(PFX) :].split('~')
    if body != arm or len(data) != 7:
        raise ValueError('arm or layout mismatch')
    pose = Layout(*(int(i) / 1000.0 for i in data))
    seed = valid_seed(int(num))
    if pose.code(arm, seed) != layout:
        raise ValueError('noncanonical tray identifier')
    return pose, seed


def sample(seed, *, profile='centre'):
    """A stratified magazine rotation, plus independent translations. No retries or policy input."""
    seed = valid_seed(seed)
    x, yaw, offset, radius, feed, dx, dy = np.random.default_rng(
        np.random.SeedSequence([772441, seed])
    ).uniform(-1.0, 1.0, 7)
    if profile not in ('centre', 'transfer', 'extended'):
        raise ValueError('layout family')
    X = 348.0 if profile == 'transfer' else 404.0
    sign = 1.0 if seed % 2 else -1.0
    theta = sign * (86.0 + yaw * 9.0)
    origin = np.array([X + 9.0 * x, sign * 53.0 + offset * 13.0])
    # Translation is in the board frame. Magazine rotation is a separate fabrication variable.
    source = origin + R3(theta)[:2, :2] @ [-128.0 + 5.0 * dx, sign * (37.0 + 9.0 * dy)]
    angle = [-26.0, 19.0, 42.0, -47.0, -6.0, 9.0, 64.0, -71.0][seed % 8] + feed * 4.0
    if profile == 'centre':
        # Service the exposed ICSP end of the PCB. The taller I/O connectors
        # sit behind it. Keep a clear side aisle for the feeder. Board and tray
        # stay near the central work area whichever hand eventually moves.
        theta = sign * (174.0 + yaw * 5.0)
        tx = 366.0 + dx * 8.0
        ty = sign * (14.0 + dy * 7.0)
        y = ty + sign * (91.0 + offset * 5.0)
        return Layout(
            410.0 + 8.0 * x,
            y,
            theta,
            tx,
            ty,
            (theta + angle + 180.0) % 360.0 - 180.0,
            36.0 + 6.0 * radius,
        )
    return Layout(*origin, theta, *source, theta + angle, 36.0 + radius * 6.0)


@dataclass(frozen=True)
class Geometry(Config):
    magazine: float = -90.0


def setup(layout, side='L', variant='nominal', precision='full'):
    if variant not in set(DIAMETERS) | set(FAULTS):
        raise ValueError('unknown lead or drilled hole')
    if precision not in DT:
        raise ValueError('precision')
    diff = [layout.tray_x - layout.x, layout.tray_y - layout.y]
    delta = R3(layout.yaw)[:2, :2].T @ diff
    c = Geometry(
        X=layout.x,
        Y=layout.y,
        angle=layout.yaw,
        feed_x=float(delta[0]),
        feed_y=float(delta[1]),
        magazine=layout.tray_yaw,
        step=DT[precision],
        diameter=DIAMETERS.get(variant, 0.95),
        hand=side,
        head_yaw=layout.tray_yaw - layout.yaw,
        **FAULTS.get(variant, {}),
    )
    c.check()
    return c


def radial_um(diameter, width=WIDTH, facets=64):
    """Diagonal of a square post against an inscribed polygon. No tilt or flex assumed."""
    h = (diameter - math.sqrt(2.0) * width) * 0.5
    return 1000.0 * h * math.cos(math.pi / facets)
