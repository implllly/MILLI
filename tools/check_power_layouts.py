"""Layout regressions for the two open laptop assemblies. No motion planning."""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))
from milli_living.laptop_power import COVER, LENGTH, STEP, LaptopPower, clear_display
from milli_living.laptop_usbc import LaptopUSB
from milli_living.roster import yaw


def check(kind, seeds):
    edges = []
    for seed in range(seeds):
        s = kind(seed)
        assert clear_display(s.port, s.angle, s.opening, s.back)
        assert abs(s.start[2] - s.half_height - 0.04) < 1.0e-7
        # Reconstruct every relaxed bend independent of the rejection sampler.
        angles = s.heading + np.cumsum(s.route)
        grip = s.start[:2] - s.grip * np.array([math.cos(s.heading), math.sin(s.heading)])
        chain = grip - STEP * np.column_stack((np.cos(angles), np.sin(angles))).cumsum(axis=0)
        line = np.vstack((s.start[:2], grip, chain))
        np.testing.assert_allclose(np.linalg.norm(np.diff(line[1:], axis=0), axis=1), STEP)
        assert np.max(abs(s.route)) < 1.32
        assert 676.0 < abs(chain[-1, 1]) < 745.0
        assert np.all((line[:, 0] > 131.0) & (line[:, 0] < 717.0))
        local = (line - s.port[:2]) @ yaw(s.angle)[:2, :2]
        rear = s.back + LENGTH * abs(math.cos(s.opening)) + COVER / 2
        free = (
            (local[:, 0] < -26.0)
            | (local[:, 1] < -rear - 26.0)
            | (local[:, 1] > LENGTH - s.back + 26.0)
        )
        assert free.all(), (s.category, seed)
        edges.append((len(chain), int(np.sign(chain[-1, 1]))))
    assert {side for _, side in edges} == {-1, 1}
    sizes = [n for n, _ in edges]
    return dict(
        segments=[min(sizes), max(sizes)], exits=[sum(x == s for _, x in edges) for s in (-1, 1)]
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=4096)
    args = parser.parse_args()
    if args.seeds < 16:
        parser.error("Use at least 16 layouts to cover both edges")
    # Before correcting the display volume, this proposal touched link6 on
    # the right dual Piper arm in the first 20 ms of seed 11.
    assert not clear_display(
        np.array([408.444339, -152.659729]), -0.352715499, 1.83244447, LaptopPower.back
    )
    print(
        json.dumps(
            dict(
                seeds=args.seeds,
                barrel=check(LaptopPower, args.seeds),
                usb_c=check(LaptopUSB, args.seeds),
            )
        )
    )


if __name__ == "__main__":
    main()
