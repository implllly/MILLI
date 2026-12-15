"""Joint selection of approach, wrist roll, pitch and contact position.

No component- or robot-specific hand label, pitch, or pickup location is forced.
The geometrical path is solely a witness for authoring. It produces no actions.
"""

from dataclasses import replace
import math
import numpy as np
import mujoco as mj

from openports.reach import candidate, available, Unsupported
from openports.audit import Guard, drive_space
from .envelope import visible


def limits(v):
    """Only the gripping part of the original pads determines the allowable support."""
    d = v.d
    middle = v.r.xyz(d)
    f = d.xmat[v.r.wrist].reshape(3, 3) @ v.r.fixed.T
    ends = []
    for i in v.original_pads:
        if v.m.geom_type[i] != mj.mjtGeom.mjGEOM_BOX:
            raise ValueError('pad topology')
        radius = np.sum(abs(f[:, 0] @ d.geom_xmat[i].reshape(3, 3)) * v.m.geom_size[i]) * 1000.0
        center = (d.geom_xpos[i] * 1000.0 - middle) @ f[:, 0]
        ends.extend([center - radius, center + radius])
    mould = v.m.geom('mould')
    front, back = -mould.pos[0] * 1e3 + np.array([-1.0, 1.0]) * mould.size[0] * 1e3
    width = 2.0 * mould.size[1] * 1000.0
    reach = max(ends)
    offset = round(float(np.clip(reach + v.c.depth + 2.2 - v.c.grab, 0.0, 4.0)), 3)
    # Centre stays well inside the grippable material. Leave clearance at the face
    # of the housing for the outer edge of the raised finger flank.
    last = min(back - 0.20 * (back - front), front + reach - 0.02 * width)
    room = round(max(0.0, float(last - v.c.grab)), 3)
    return dict(
        span_mm=[min(ends), reach],
        mould_mm=[front, back],
        width_mm=width,
        start_shift=offset,
        extra_shift=room,
    )


def select(v):
    zone = limits(v)
    guard = Guard(v)
    evaluated = []
    feasible = []
    previous = set()

    def test(tilt, reverse, slide, angle):
        key = (tilt, reverse, slide, angle)
        if key in previous:
            return None
        previous.add(key)
        row, q, path = candidate(v, guard, tilt, reverse, slide, angle)
        if not row['rejected'] and not available(row):
            row['rejected'].append('masked_initial_contact')
        evaluated.append(row)
        if not row['rejected']:
            feasible.append((row, q, path))
        return row

    def approach(tilt, reverse, slide):
        a = test(tilt, reverse, slide, 0.0)
        if a is None:
            return None
        if 'sight' in a and a['rejected']:
            for side in (-90.0, 90.0):
                test(tilt, reverse, slide, side)
        return a

    for reverse in (False, True):
        for tilt in (0.0, 8.0, 15.0):
            approach(tilt, reverse, 0.0)
            if not zone['start_shift']:
                continue
            first = approach(tilt, reverse, zone['start_shift'])
            if first is None or 'guard' not in first:
                continue
            gap = first['guard']['finger']['mm']
            # Refine only branches constrained by the actual fixture or the distal flank.
            if gap < min(1.0, 0.07 * zone['width_mm']) or first['guard']['unplanned']:
                last = zone['extra_shift']
                if gap > 0 and first['guard']['unplanned']:
                    last = max(0.0, zone['start_shift'] - min(gap * 0.45, 0.70))
                approach(tilt, reverse, round(last, 3))
                if tilt == 0.0 and gap < 0.50:
                    for s in sorted({zone['start_shift'], zone['extra_shift']}):
                        approach(4.0, reverse, s)
    record = dict(
        arm=v.arm,
        station='usb_' + v.c.item,
        tip_span_mm=zone['span_mm'],
        grip_surface=zone,
        calibration=v.calibration,
        guard_meshes=v.detail,
        approaches=evaluated,
        feasible=len(feasible),
        surface_checks=0,
    )

    def rank(x):
        r = x[0]
        return round(r['cost'], 8), abs(r['entry']), abs(r['slide'])

    best = None
    for row, q, path in sorted(feasible, key=rank):
        # The extra surface term is nonnegative, so worse lower bounds cannot win.
        if best is not None and rank((row,)) > rank(best):
            continue
        check = visible(v, drive_space(v, q, path.gaps), path, v.r.spec.fingers, v.arm)
        record['surface_checks'] += 1
        row['surface'] = check
        floor = check['surface_lower_bound_mm']
        if floor <= 0.002:
            row['rejected'].append('nonpositive_render_margin')
            continue
        threshold = 0.10 * zone['width_mm']
        row['costs']['surface'] = 0.50 * max(0.0, 1.0 - floor / threshold) ** 2
        row['cost'] = math.fsum(row['costs'].values())
        if best is None or rank((row,)) < rank(best):
            best = row, q, path
    if best is None:
        raise Unsupported(record)
    win, q, path = best
    final, x, verified = candidate(
        v, guard, win['pitch'], win['flip'], win['slide'], win['entry'], verify=True
    )
    if not available(final) or not np.array_equal(x, q):
        raise ArithmeticError('grasp replay')
    final['costs'] = win['costs']
    final['cost'] = win['cost']
    final['surface'] = win['surface']
    final['reach_from_mould_mm'] = float(
        np.linalg.norm(verified.points[0] - verified.points[verified.keys[2]]) * 1e3
    )
    v.c = replace(v.c, grab=final['grab'])
    v.ready = (x[0].copy(), float(verified.gaps[0]))
    v.reset()
    if v.d.ncon or np.linalg.norm(v.r.xyz(v.d) - 1e3 * verified.points[0]) > 0.0001:
        raise ArithmeticError('inconsistent physical reset')
    record['selected'] = final
    return record
