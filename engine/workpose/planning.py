"""Select a pre-grasp from the actual geometry of one scene, before the policy runs."""

import math
from dataclasses import asdict, dataclass

import numpy as np

from .contact import Pickup, masking
from .corridor import corridor, fixture_model
from .design import TASKS, Mount, Placement, attitude, fixture, valid_seed
from .geometry import scene, summarize
from .kinematics import candidates, extension

PITCHES = {
    'rj45': (0.0, 7.0, 11.0, 16.0),
    'usb_a': (-7.0, 0.0, 7.0, 11.0, 16.0),
    'usb_c': (-7.0, 0.0, 7.0, 11.0, 16.0),
}


class Unavailable(ValueError):
    def __init__(self, record):
        self.record = record
        super().__init__(
            'no admissible pre-grasp at this placement. See exception.record for constraints'
        )


@dataclass(frozen=True)
class Choice:
    mount: Mount
    record: dict

    @property
    def layout(self):
        return self.mount.layout

    @property
    def cameras(self):
        return self.mount.cameras


def sample(station, seed):
    """One physical layout per seed. No rejection sampling or hand-conditioned fixture motion."""
    seed = valid_seed(seed)
    index = tuple(TASKS).index(station)
    rng = np.random.default_rng(np.random.SeedSequence([203515, index, seed]))
    sign = rng.choice([-1.0, 1.0])
    limits = {
        'rj45': ((397.0, 425.0), (54.0, 72.0), (-7.0, 7.0), (-9.0, 9.0)),
        'usb_c': ((404.0, 427.0), (50.0, 66.0), (-5.0, 6.0), (-7.0, 8.0)),
        'usb_a': ((407.0, 427.0), (53.0, 66.0), (-5.0, 5.0), (-6.0, 6.0)),
    }
    xlim, yawlim, along, across = limits[station]
    return Placement(
        rng.uniform(*xlim),
        rng.uniform(-25.0, 25.0) + sign * 16.0,
        sign * rng.uniform(*yawlim),
        rng.uniform(*along),
        rng.uniform(*across),
        rng.uniform(31.0, 47.0),
    )


def effort(row):
    """Dimensionless design preferences. No measured success or fixed hand preference.
    The nose constraint concerns the *physical extension* relative to the destination.
    Saturate improvements far from joint limits and from the other arm.
    """
    a = row['motion']
    room = row['clearance']
    rays = row['occlusion']
    tip = rays['head_tip_blocked_of_5']
    port = rays['head_port_blocked_of_15']
    loss = {
        'housing_towards_port': 3.0 * max(0.0, row['housing_axial_mm']) / 144.0,
        'joint_limit': 1.4 * max(0.0, 1.0 - a['margin_deg'] / 20.0) ** 2,
        'other_arm': 1.2 * max(0.0, 1.0 - room['other']['mm'] / 80.0) ** 2,
        'arm_to_fixture': 0.5 * max(0.0, 1.0 - room['fixture']['mm'] / 50.0) ** 2,
        'hand_to_fixture': 0.4 * max(0.0, 1.0 - room['jaw']['mm'] / 3.0) ** 2,
        'port_at_pick': 0.90 * sum(port[:3]) / 45.0,
        'port_on_approach': 0.35 * sum(port[3:]) / 30.0,
        'plug_at_pick': 0.75 * tip[0] / 5.0 + 0.15 * tip[1] / 5.0,
        'joint_motion': 0.55 * a['travel_deg'] / 180.0,
        'wrist_bend': 0.23 * row['peak_j6_deg'] / 120.0,
        'wrist_edge': 0.40 * max(0.0, 1.0 - rays['wrist_pickup_margin_px'] / 35.0) ** 2,
        'approach_tilt': 0.18 * abs(row['pitch_deg']) / 16.0,
    }
    return loss


def rank(row):
    return round(row['cost'], 9), -row['motion']['margin_deg'], row['motion']['travel_deg']


def select(station, seed=0, placement=None, *, side=None, tail=None, pitch=None):
    """Choose once from all branches at *this* placement. Optional constraints for ablations."""
    return _select(station, seed, placement, side, tail, pitch)


def _select(station, seed, placement, side, tail, pitch, *, registered=None):
    # The original fixed cases have unrounded floating-point fixture transforms.
    # Evaluate those directly. Placement is for reporting only in this mode.
    seed = valid_seed(seed)
    if (
        station not in TASKS
        or side not in (None, 'L', 'R')
        or (tail is not None and type(tail) is not bool)
    ):
        raise ValueError('station, side or tail')
    if pitch is not None and (not math.isfinite(pitch) or abs(pitch) > 25.0):
        raise ValueError('pitch outside +/-25 degrees')
    p = sample(station, seed) if placement is None else placement
    if not isinstance(p, Placement):
        raise TypeError('expected Placement')
    c = fixture(station, p, seed) if registered is None else registered
    if registered is not None and (p.backoff or c.backoff):
        raise ValueError("fixed fixtures have no additional staging offset")
    path = corridor(c)
    record = dict(
        station=station,
        seed=seed,
        placement=asdict(p),
        generated=placement is None,
        samples=len(path.points),
        view=path.view(),
        rejected_layout=[],
        alternatives=[],
    )
    invalid = record['rejected_layout']
    if record['view']['image_margin_px'] < 0.0:
        invalid.append('outside_head')
    v, border = fixture_model(c)
    record['cable_edge_mm'] = border
    if border < 0.0:
        invalid.append('cable_outside_surface')
    if invalid:
        raise Unavailable(record)
    guards, fixed = scene(v)
    kit = Pickup(c, v)
    admissible = []
    tilts = PITCHES[station] if pitch is None else (round(pitch, 3),)

    def consider(entry, path):
        view = path.view()
        if view['image_margin_px'] < 0.0:
            return
        for tilt in tilts:
            for behind in (True, False) if tail is None else (tail,):
                r = attitude(path.frame, tilt, behind)
                rotations = np.broadcast_to(r, (len(path.points), 3, 3))
                for hand in 'LR' if side is None else side:
                    choices, missing = candidates(path.points, rotations, hand)
                    axial = float((r @ extension(hand)) @ path.frame[:, 0])
                    opt = dict(
                        entry_mm=entry, side=hand, tail=behind, pitch_deg=tilt, housing_axial_mm=axial
                    )
                    if not choices:
                        record['alternatives'].append(
                            dict(
                                **opt,
                                unavailable_samples=missing,
                                rejected=['unreachable' if missing else 'branch_jump'],
                            )
                        )
                    for q, desc in choices:
                        full = path.full_q(c, hand, q)
                        distance, err = summarize(guards, fixed, hand, full)
                        rejected = [key for key, value in distance.items() if value['mm'] <= 0.0]
                        row = dict(
                            **opt,
                            motion=desc,
                            clearance=distance,
                            verification_mm=float(err),
                            peak_j6_deg=float(np.degrees(np.max(abs(q[:, 5])))),
                            rejected=rejected,
                        )
                        record['alternatives'].append(row)
                        if rejected:
                            continue
                        contact = kit.check(hand, full, path.keys)
                        row['pickup'] = contact
                        if not contact['opposed'] or contact['unexpected_contacts']:
                            rejected.append('approach_contact')
                            continue
                        row['occlusion'] = masking(path, full, hand)
                        if row['occlusion']['wrist_pickup_margin_px'] < 0.0:
                            rejected.append('outside_wrist')
                            continue
                        row['view'] = view
                        row['costs'] = effort(row)
                        row['cost'] = math.fsum(row['costs'].values())
                        mount = Mount(station, p, seed, hand, behind, tilt, tuple(desc['branch']), entry)
                        row['layout'] = mount.layout
                        admissible.append((row, mount))

    consider(0.0, path)
    if p.backoff > 0.0:
        # The operator's installation stays put. Move only the open hand away
        # from the viewing ray if it obscures the workpiece at the initial pose.
        occ = min(admissible, key=lambda item: rank(item[0]))[0]['occlusion'] if admissible else None
        if not occ or occ['head_tip_blocked_of_5'][0] > 1 or occ['head_port_blocked_of_15'][0] > 7:
            for offset in (-32.0, 32.0):
                consider(offset, corridor(fixture(station, p, seed, offset)))
    if not admissible:
        raise Unavailable(record)
    winner, mount = min(admissible, key=lambda item: rank(item[0]))
    record['view'] = winner['view']
    if mount.entry:
        record['samples'] = len(corridor(fixture(station, p, seed, mount.entry)).points)
    record['selected'] = winner
    record['feasible'] = len(admissible)
    return Choice(mount, record)
