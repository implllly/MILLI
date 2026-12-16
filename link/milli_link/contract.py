"""Observation boundary for the public MILLI-Grus 1.0 Interface."""

from dataclasses import asdict
from pathlib import Path
import re

import numpy as np

from .wire import decode, encode, require

MOUNTS = decode(Path(__file__).with_name('mounts.json').read_bytes())
PORT_KEYS = set('arm action profile task start hz cameras chunk low high calibration horizon control_hand'.split())
MATCH_KEYS = set('task arm start action hz cameras profile dim'.split())
CAL_KEYS = set('arm command rate joints wrist calibration_sha256 calibration_type units task'.split())
PROPRIO = set('q dq tcp gripper target_q target_gripper'.split())
PRIV = set(
    """plug socket latch_rad leaf_rad actor_input
screw key fixture feed rack free_velocity cable lid spring_deflection
bridge_pose velocity stock pins rests probe stroke card latch plate serial order source seat lever hinge
lens retainer barrel lens_supply ring_supply springs lens_velocity retainer_velocity
module bay pawl centres material_xyzw slides axis pickup seal bearing inner_angle clip holes
ferrule port tray wire_end terminal_motion gate_centres nodes angles angular_rate hinge_rate stand""".split()
)


def public(port):
    p = decode(encode(asdict(port)))
    require(set(p) == PORT_KEYS, 'unsupported Interface')
    mode = p['profile']
    require(mode in ('rgb', 'rgb_proprio', 'proprio', 'state'), 'profile')
    require(p['action'] in ('delta_base', 'delta_tool', 'joint', 'pose_base'), 'unknown command')
    require(1 <= p['chunk'] <= 64 and p['hz'] > 0 and p['horizon'] > 0, 'clock')
    lo, hi = np.asarray(p['low']), np.asarray(p['high'])
    require(lo.shape == hi.shape and lo.ndim == 1 and 1 <= lo.size <= 64 and np.all(lo <= hi), 'limits')
    cams = p['cameras']
    options = [
        c for task, arm, start, c in MOUNTS if [task, arm, start] == [p['task'], p['arm'], p['start']]
    ]
    # A deliberately requested legacy active pair is only valid on its own
    # chain. Mounted runs always use the full registration above.
    if (p['arm'] == 'ac' and p['control_hand'] in ('left', 'right') and
            ['head', 'left_wrist', 'right_wrist'] in options):
        options.append(['head', p['control_hand'] + '_wrist'])
    require(
        options and (cams in options if mode.startswith('rgb') else cams == []),
        'unregistered sensors, task, arm or start',
    )
    hand = p['control_hand']
    if p['arm'] == 'ac':
        require(hand in ('left', 'right', 'both'), 'invalid AC-One control hand')
        blocks = 2 if hand == 'both' else 1
        require(lo.size == blocks * (8 if p['action'] == 'pose_base' else 7),
                'control hand or action width')
    else:
        require(hand == 'single', 'unexpected hand selection')
    c = p['calibration']
    if mode == 'rgb_proprio':
        require(isinstance(c, dict) and set(c) == CAL_KEYS, 'calibration fields')
        require(
            c['arm'] == p['arm']
            and c['task'] == p['task']
            and c['command'] == p['action']
            and c['rate'] == p['hz'],
            'incompatible calibration',
        )
        wrist = cams[1] if hand == 'single' else ('both' if hand == 'both' else hand + '_wrist')
        require(c['wrist'] == wrist, 'wrist and action chain differ')
        if p['arm'] == 'ac':
            sides = ('left', 'right') if hand == 'both' else (hand,)
            require(len(c['joints']) == 8 * len(sides) and
                    all(c['joints'][8*i] == side + '_j1' for i, side in enumerate(sides)),
                    'AC-One joint registration')
        require(re.fullmatch('[a-f0-9]{64}', c['calibration_sha256']), 'calibration hash')
    else:
        require(c is None, 'unexpected calibration')
    return p


def signature(p):
    result = {k: p[k] for k in sorted(MATCH_KEYS - {'dim'})}
    result['dim'] = len(p['low'])
    if p['arm'] == 'ac':
        result['control_hand'] = p['control_hand']
    if p['calibration'] is not None:
        result['calibration_sha256'] = p['calibration']['calibration_sha256']
    return result


def match(p, cfg):
    require(
        set(cfg) <= set('match python script settings startup_s timeout_s allow_state width'.split()),
        'unknown config key',
    )
    expected = signature(p)
    got = cfg['match']
    require(isinstance(got, dict) and set(got) == set(expected), 'missing or unknown match keys')
    for k, v in expected.items():
        require(type(got[k]) is type(v) and got[k] == v, 'model mismatch: ' + k)
    require(
        cfg.get('allow_state', False) is (p['profile'] == 'state'),
        'allow_state must explicitly match state mode',
    )
    require(isinstance(cfg.get('settings', {}), dict), 'model settings')
    if p['cameras']:
        require(
            type(cfg.get('width')) is int and 64 <= cfg['width'] <= 2048 and cfg['width'] % 16 == 0,
            'image width',
        )
    else:
        require('width' not in cfg, 'unexpected image width')


def packet(p, width, o, skill):
    text_keys = {'instruction'} if skill is None else {'instruction', 'subtask'}
    mode = p['profile']
    required = {'time_s'} | text_keys
    optional = set()
    if mode != 'rgb':
        required |= PROPRIO
        optional.add('finger_q')
    if mode == 'rgb_proprio':
        required.add('finger_q')
    if mode == 'state':
        optional |= PRIV
    if p['cameras']:
        required |= {'images', 'exposure_s'}
    require(required <= set(o) <= required | optional, 'observation fields outside declared profile')
    txt = {k: o[k] for k in text_keys}
    require(all(isinstance(v, str) and 1 <= len(v) <= 4096 for v in txt.values()), 'instruction')
    arrays = {}
    for k, v in o.items():
        if k in text_keys or k == 'images':
            continue
        require(
            isinstance(v, np.ndarray)
            and v.ndim == 1
            and v.dtype.kind in 'fiu'
            and np.all(np.isfinite(v)),
            'invalid ' + k,
        )
        arrays[k] = v
    require(o['time_s'].shape == (1,) and o['time_s'][0] >= 0, 'time')
    if mode != 'rgb':
        require(
            o['q'].shape == o['target_q'].shape == o['dq'].shape
            and o['gripper'].shape == o['target_gripper'].shape,
            'proprioception',
        )
        g = len(o['gripper'])
        n = len(o['q'])
        require(g in (1, 2) and n > 0 and len(o['tcp']) == 7 * g, 'gripper or pose dimensions')
        if 'finger_q' in o:
            require(len(o['finger_q']) == 2 * g, 'finger dimensions')
        if mode == 'rgb_proprio':
            require(
                g == (2 if p['control_hand'] == 'both' else 1)
                and n + 2 * g == len(p['calibration']['joints']),
                'joint registration',
            )
        dim = n + g if p['action'] == 'joint' else g * (8 if p['action'] == 'pose_base' else 7)
        require(len(p['low']) == dim, 'action and proprioception dimensions')
    if p['cameras']:
        require(o['exposure_s'].shape == (1,) and 0 <= o['exposure_s'][0] <= o['time_s'][0], 'exposure')
        require(set(o['images']) == set(p['cameras']), 'camera keys')
        for k in p['cameras']:
            im = o['images'][k]
            require(
                isinstance(im, np.ndarray)
                and im.dtype == np.uint8
                and im.ndim == 3
                and im.shape[1:] == (width, 3)
                and 1 <= im.shape[0] <= 2048,
                'raw HWC RGB',
            )
            arrays['image/' + k] = im
    return txt, arrays
