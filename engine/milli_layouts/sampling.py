"""Fresh, seeded layouts for MILLI. All proposal randomness lives on the evaluator side."""
from dataclasses import dataclass
from numbers import Integral
from secrets import randbits

import numpy as np

VERSION = "milli-layouts-a1"
MAX_PROPOSALS = 32


class Infeasible(Exception):
    """A known geometric constraint failed before the first action."""


class NoLayout(RuntimeError):
    """The sampler ran out of proposals. Never substitute a frozen scene."""


def check_seed(value):
    if isinstance(value, bool) or not isinstance(value, Integral) or not 0 <= value < 2**32:
        raise ValueError("layout seed must be a uint32")
    return int(value)


def fresh_seed(previous=None):
    while True:
        seed = randbits(32)
        if seed != previous:
            return seed


@dataclass(frozen=True)
class Draw:
    station: int
    seed: int
    attempt: int

    def rng(self, stream=0):
        # Keep the geometry independent of language, images, action space, methods,
        # wall clock, worker count and the number of random draws in previous tries.
        # Subtasks on the same cell share a coordinate system.
        key = [0x4D494C41, 1, self.station, self.seed, self.attempt, stream]
        return np.random.Generator(np.random.PCG64(np.random.SeedSequence(key)))


def vec(points):
    return np.round(np.asarray(points, dtype=np.float64), 6).tolist()


def pose(source, target, angle, **extra):
    return dict(source_mm=vec(source), target_mm=vec(target), yaw_deg=round(float(angle), 6), **extra)


def check_head(*points):
    """A bound on the fixed head image. This is not an occlusion test."""
    from workpose.kinematics import project
    xy = project(points)
    if np.minimum(xy, [639, 479] - xy).min() < 12:
        raise Infeasible("head_border")
