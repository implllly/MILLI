"""RJ45 grip continuity from the unfiltered solver trace (seconds, mm, N)."""

import numpy as np


def insertion_grip(moving, dt):
    time, depth, force = moving[:, 0], moving[:, 1], moving[:, 15:17]
    live = (depth >= 0.0) & (depth < 11.65)
    samples = int(live.sum())
    valid = (
        samples > 0
        and np.isfinite(dt)
        and dt > 0
        and np.isfinite(time).all()
        and np.isfinite(depth).all()
        and np.isfinite(force[live]).all()
        and np.allclose(np.diff(time), dt, rtol=1e-6, atol=1e-12)
    )
    if not valid:
        return False, dict(
            grip_samples=samples,
            min_grip=None,
            grip_recovered=False,
            grip_longest_ms=None,
            grip_loss_ms=None,
        )

    weak = force <= 0.01
    loss = live & weak.any(axis=1)
    # Locate runs before slicing: crossing a window boundary cannot supply
    # a missing neighbour. Switching fingers cannot restart a loss timer.
    edges = np.diff(np.r_[False, loss, False].astype(np.int8))
    start, stop = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)
    peak = int(np.max(stop - start, initial=0)) * dt
    total = int(loss.sum()) * dt
    held = live & ~loss
    recovered = (
        not weak[loss].all(axis=1).any()
        and not loss[0]
        and not loss[-1]
        and held[start - 1].all()
        and held[stop].all()
        and (np.diff(depth)[loss[:-1] | loss[1:]] >= 0.0).all()
    )
    ok = recovered and peak <= 0.000025 + 1e-12 and total <= 0.00025 + 1e-12
    return bool(ok), dict(
        grip_samples=samples,
        min_grip=float(force[live].min()),
        grip_recovered=bool(recovered),
        grip_longest_ms=peak * 1000.0,
        grip_loss_ms=total * 1000.0,
    )
