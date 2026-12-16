"""Select a natural open-hand start at a pre-existing layout.

Nominal CAD and arm metadata only. The assembly episode has no access to
placement guidance, IK witnesses, hand selection or a hidden insertion action.
"""

from dataclasses import asdict, dataclass
import math
import numpy as np
from .scene import Header
from .corridor import sweep, branches
from .space import Space, transverse
from .design import Layout, ARMS


class Unavailable(ValueError):
    def __init__(self, report):
        self.record = report
        super().__init__('No visible collision-free start for this layout and robot. See .record.')


@dataclass
class Decision:
    station: Header
    report: dict
    probe: object
    trajectory: np.ndarray


def loss(row, wrist):
    g = row['clearance']
    v = row['views']
    a = row['motion']

    def miss(stage, cam, obj):
        return 1.0 - v[stage][cam][obj]['unmasked'] / 6

    def low(x, u):
        return max(0.0, 1.0 - x / u) ** 2

    terms = dict(
        wrist_limit=1.4 * low(a['margin_deg'], 20.0),
        wrist_turn=0.22 * row['joint_last_max_deg'] / 135.0,
        travel=0.50 * a['travel_deg'] / 180.0,
        links=0.65 * low(g['arm']['mm'], 40.0),
        fingers=0.50 * low(g['finger']['mm'], 6.0),
        tips=0.48 * low(g['blade']['mm'], 0.5),
        separation=0.50 * low(g['self']['mm'], 40.0),
        head_align=0.50 * miss('align', 'head', 'holes'),
        head_clear=0.35 * miss('clear', 'head', 'holes'),
        wrist_align=0.35 * miss('align', wrist, 'holes'),
        wrist_pickup=0.45 * miss('pick', wrist, 'source'),
        # Keep all pins away from the image edge. Prefer a smooth through-motion,
        # but let visibility, link clearance and reach outweigh an approach turn.
        wrist_start=0.76 * low(v['start'][wrist]['source']['margin'], 0.26),
        head_border=0.33 * low(min(v['start']['head'][s]['margin'] for s in ('source', 'holes')), 0.12),
        entry_reversal=0.12 * (1.0 - math.cos(math.radians(row['entry_deg']))),
        wrist_coverage=0.5 * miss('start', wrist, 'source'),
        head_coverage=0.95 * miss('start', 'head', 'source') + 0.75 * miss('start', 'head', 'holes'),
    )
    if row['extension'] is not None:
        x = row['extension']
        terms.update(
            other_arm=1.1 * low(g['other']['mm'], 70.0),
            over_target=1.45 * max(0.0, x['from_pick_cos']) + 0.55 * max(0.0, x['mean_cos']),
        )
    return terms


def assess(s, space, path, q, motion, verify=False):
    poses = path.drive_space(s, q)
    row = dict(
        hand=s.side,
        face_deg=path.face,
        entry_deg=path.shift,
        yaw_shift_deg=s.layout.correction,
        grip_height_mm=path.height,
        closed_mm=float(path.gap.min()),
        released_mm=float(path.gap[path.ids[8]]),
        open_mm=float(path.gap[0]),
        samples=len(q),
        keys=list(path.ids),
        motion=motion,
        joint_last_max_deg=float(np.rad2deg(np.abs(q[:, -1]).max())),
        extension=transverse(s, path),
        rejected=[],
    )
    issues = row['rejected']
    g = row['clearance'] = space.distances(poses, verify=verify)
    for k in g:
        if g[k]['mm'] <= 0.002:
            issues.append('interference_' + k)
    if issues:
        return row
    check = row['touch'] = space.contacts(path, poses)
    if not check['opposed']:
        issues.append('pinch')
    if check['unplanned']:
        issues.append('contact')
    if issues:
        return row
    view = row['views'] = space.visibility(path, poses)
    wrist = s.active_wrist
    for cam, obj in [('head', 'holes'), ('head', 'source'), (wrist, 'source')]:
        profile = view['start'][cam][obj]
        if profile['fraction'] < 1.0:
            issues.append('outside_' + cam + '_' + obj)
        if profile['unmasked'] < 4:
            issues.append('masked_' + cam + '_' + obj)
    if not issues:
        row['costs'] = loss(row, wrist)
        row['cost'] = math.fsum(row['costs'].values())
        row['q0'] = q[0].tolist()
        row['q_pick'] = q[path.ids[3]].tolist()
        row['q_release'] = q[path.ids[7]].tolist()
    return row


def select(layout, arm, *, diagnostic=False, hand='auto'):
    if not isinstance(layout, Layout) or arm not in ARMS:
        raise ValueError('registered layout and carrier required')
    record = dict(arm=arm, layout=asdict(layout), source='nominal', alternatives=[])
    possible = []
    from robot_views import check_hand
    check_hand(hand, arm)
    sides = ('L', 'R') if arm == 'ac' else ('S',)
    for side in sides if hand == 'auto' else (hand[0].upper(),):
        s = Header(layout, arm, side)
        region = Space(s)
        for face in [0, 180, 90, -90]:
            options = []
            # Evaluate a full circle before scoring the face. A visible pin may
            # still be only one pixel away from clipping. No preferred hand.
            for angle in [0.0, -45.0, 45.0, -90.0, 90.0, -135.0, 135.0, 180.0]:
                prefix = dict(hand=side, face_deg=face, entry_deg=angle)
                path = sweep(s, face, angle)
                choices, fail = branches(s, path)
                if not choices:
                    record['alternatives'].append(dict(**prefix, rejected=['ik'], **fail))
                for q, motion in choices:
                    rec = assess(s, region, path, q, motion)
                    record['alternatives'].append(rec)
                    if not rec['rejected']:
                        options.append((rec, s, region, q, path))
                # A missing initial solution is independent of the entry offset:
                # the single-arm solve always starts at the same closed pickup.
                if not diagnostic and not choices and not s.dbl and fail.get('reason') == 'seed':
                    break
            possible.extend(options)
    record['available'] = len(possible)
    if not possible:
        raise Unavailable(record)

    def rank(x):
        r = x[0]
        return (round(r['cost'], 8), -r['motion']['margin_deg'], r['motion']['travel_deg'])

    win, s, region, q, path = min(possible, key=rank)
    checked = assess(s, region, path, q, win['motion'], verify=True)
    assert not checked['rejected'] and abs(checked['cost'] - win['cost']) < 1e-8
    record['selected'] = checked
    s.ready = (q[0].copy(), float(path.gap[0]))
    s.reset()
    if s.d.ncon or np.linalg.norm(s.d.site(s.tip).xpos * 1000.0 - path.xyz[0]) > 0.0002:
        raise ArithmeticError('invalid feeder pose')
    return Decision(s, record, path, q)
