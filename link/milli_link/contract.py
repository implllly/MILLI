"""Validate the public milli.robot/1 envelope before starting a policy."""

from dataclasses import asdict
import hashlib
import json

import numpy as np

from .wire import decode, encode, require

PORT_KEYS = set("arm action profile task start hz cameras chunk low high calibration horizon "
                "control_hand version robot task_id mounted_sides active_sides".split())
MATCH_KEYS = set("version task arm start action hz cameras profile dim control_hand".split())
CAL_KEYS = set("frame joints sides wrist tcp gap_m units cameras calibration_sha256 robot_sha256".split())
PROPRIO = set("q dq tcp gripper target_q target_gripper finger_q".split())
PRIV = set(
    """plug socket latch_rad leaf_rad actor_input
screw key fixture feed rack free_velocity cable lid spring_deflection
bridge_pose velocity stock pins rests probe stroke card latch plate serial order source seat lever hinge
lens retainer barrel lens_supply ring_supply springs lens_velocity retainer_velocity
module bay pawl centres material_xyzw slides axis pickup seal bearing inner_angle clip holes
ferrule port tray wire_end terminal_motion gate_centres nodes angles angular_rate hinge_rate stand""".split()
)


def public(port):
    from engine.milli_robots.protocol import COMMANDS, CONTROL_HZ, OBSERVATIONS

    p = decode(encode(asdict(port)))
    require(set(p) == PORT_KEYS, 'unsupported Interface')
    mode = p['profile']
    require(mode in OBSERVATIONS, 'profile')
    require(p['action'] in COMMANDS, 'unknown command')
    require(all(type(p[k]) is int for k in ('chunk', 'hz', 'horizon')) and
            1 <= p['chunk'] <= 64 and p['hz'] in CONTROL_HZ and p['horizon'] > 0, 'clock')
    lo, hi = np.asarray(p['low']), np.asarray(p['high'])
    require(lo.shape == hi.shape and lo.ndim == 1 and 1 <= lo.size <= 64 and np.all(lo <= hi), 'limits')
    from engine.milli_robots import resolve, robot_digest
    from engine.milli_robots.signals import VERSION, task_id
    from milli_eval.dimensions import catalog

    require(p["version"] == VERSION and p["robot"] == p["arm"] and p["task_id"] in catalog()
            and task_id(p["task"]) == p["task_id"], "unregistered task or protocol")
    spec = catalog()[p["task_id"]]
    robot = resolve(p["arm"], spec["domain"], spec["native_id"])
    mounted = ["left", "right"] if robot.dual else ["right"]
    sides = p["active_sides"]
    require(p["mounted_sides"] == mounted and sides and
            sides == [v for v in mounted if v in sides], "invalid active chains")
    hand = ("both" if len(sides) == 2 else sides[0]) if robot.dual else "single"
    require(hand == p["control_hand"], "control hand mismatch")
    width = dict(joint=robot.dof+1, pose_base=8, delta_base=7, delta_tool=7)[p["action"]]
    require(lo.size == len(sides)*width, "control hand or action width")
    cams = p["cameras"]
    require(bool(cams) == mode.startswith("rgb") and len(set(cams)) == len(cams)
            and set(cams) <= set(robot.cameras), "unregistered sensors")
    c = p["calibration"]
    require(isinstance(c, dict) and set(c) == CAL_KEYS, "calibration fields")
    require(c["robot_sha256"] == robot_digest(robot.key) and c["sides"] == sides
            and len(c["joints"]) == (robot.dof+2)*len(sides)
            and len(c["gap_m"]) == len(c["tcp"]) == len(sides)
            and set(cams) <= set(c["cameras"]) <= set(robot.cameras), "incompatible calibration")
    require(c["wrist"] == ("wrist" if hand == "single" else "both" if hand == "both"
                           else hand+"_wrist"), "wrist and action chain differ")
    payload = {k: v for k, v in c.items() if k != "calibration_sha256"}
    digest = hashlib.sha256(json.dumps(payload, sort_keys=True, allow_nan=False).encode()).hexdigest()
    require(digest == c["calibration_sha256"], "calibration hash")
    return p


def signature(p):
    result = {k: p[k] for k in sorted(MATCH_KEYS - {'dim'})}
    result['dim'] = len(p['low'])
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
            type(cfg.get('width')) is int and 96 <= cfg['width'] <= 2048 and cfg['width'] % 16 == 0
            and all(p['calibration']['cameras'][name]['size_wh'] == [cfg['width'], cfg['width']*3//4]
                    for name in p['cameras']),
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
    if mode == 'state':
        optional |= PRIV | {'qpos', 'qvel', 'body_xyz', 'body_xyzw'}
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
            and (v.ndim == 1 or (mode == 'state' and k in ('body_xyz', 'body_xyzw') and v.ndim == 2))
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
        require(g == len(p['active_sides']) and n + 2*g == len(p['calibration']['joints']),
                'joint registration')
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
                and im.shape == (width*3//4, width, 3),
                'raw HWC RGB',
            )
            arrays['image/' + k] = im
    return txt, arrays
