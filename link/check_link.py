"""Offline transport checks using the shipped HDF5 and the original MILLI Harness."""

import argparse
from contextlib import contextmanager
import csv
import dataclasses
import hashlib
import json
import os
from pathlib import Path
import socket
import struct
import sys
import tempfile

import h5py
import numpy as np
import gymnasium
from milli_link import contract, wire

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('grus', type=Path, help='MILLI-Grus directory with sample and capture.py')
parser.add_argument('--workcell', type=Path, default=os.environ.get('MILLI_ROOT'))
parser.add_argument('--python', default=sys.executable, help='absolute model-side Python with NumPy')
args = parser.parse_args()
grus = args.grus.resolve()
if not args.workcell:
    parser.error('pass --workcell or set MILLI_ROOT')
root = args.workcell.resolve()
sys.path[:0] = [str(root), str(grus)]
os.chdir(root)
from capture import packet  # noqa: E402
from precisionbench import Harness, ProtocolSpec  # noqa: E402
from precisionbench.core import fingerprint  # noqa: E402
from precisionbench.evaluation import Interface, factory  # noqa: E402
from precisionbench.adapters import System  # noqa: E402


def check(test, message):
    if not test:
        raise ValueError(message)


def rows(filename):
    with (grus / 'data' / filename).open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


mounts = {r['key']: r for r in rows('camera-map.csv')}
configs = [r for r in rows('index.csv') if r['usable'] == 'True']
sigs = sorted({(r['task'], r['arm'], r['start'], mounts[r['key']]['sensors']) for r in configs})
check([[a, b, c, d.split(' + ')] for a, b, c, d in sigs] == contract.MOUNTS, 'camera manifest')
demo = grus / 'sample/demo/observations.h5'
with h5py.File(demo, 'r') as f:
    proto = json.loads(f['meta/interface'].asstr()[()])
    meta = json.loads(f['meta/launch'].asstr()[()])
    proto['calibration'] = System(**proto['calibration'])
    port = Interface(**proto)
    digest = list(f['audit/observation_digests'].asstr()[:])
    samples = [packet(f, i) for i in range(len(digest))]
    actions = f['data/actions'][:]
    indices = f['data/image_index'][:].tolist()
    flags = list(zip(f['data/terminated'][:], f['data/truncated'][:]))
check([fingerprint(o) for o in samples] == digest and indices == [0, 0, 1], 'archive digests')
expected = json.loads((HERE / 'example.json').read_bytes())
create = factory('milli_link:make')
log = dict(
    mode='saved packets only, no simulator or model weights',
    host_python=sys.version.split()[0],
    host_numpy=np.__version__,
    source_runner=meta['runner'],
    source_key=meta['case']['key'],
    source_sha256=hashlib.sha256(demo.read_bytes()).hexdigest(),
    registered_usable=len(configs),
    mount_signatures=len(sigs),
    image_index=indices,
    denied=[],
    probes=[],
)


class Saved:
    protocol = ProtocolSpec(cameras=tuple(port.cameras), maximum_chunk=port.chunk)
    action_space = gymnasium.spaces.Box(np.array(port.low), np.array(port.high), dtype=np.float64)

    def reset(self, *, seed):
        self.i = 0
        return samples[0], {}

    def step(self, u):
        check(np.array_equal(u, actions[self.i]), 'saved action changed')
        term, trunc = flags[self.i]
        self.i += 1
        return samples[self.i], 0.0, term, trunc, {}


@contextmanager
def policy(mode, port_=port, opts=None):
    cfg = dict(expected, python=args.python)
    if not port_.cameras:
        cfg.pop('width')
    if mode in ('direct', 'route'):
        cfg.update(script=str(HERE / 'example.py'), settings=dict(dispatch=mode == 'route'))
    else:
        cfg.update(script=str(HERE / 'check_worker.py'), settings=dict(mode=mode))
    if opts:
        cfg.update(opts)
    with tempfile.TemporaryDirectory(prefix='milli-link-') as d:
        path = Path(d) / 'test.json'
        path.write_text(json.dumps(cfg))
        original = os.environ.get('MILLI_POLICY_CONFIG')
        os.environ['MILLI_POLICY_CONFIG'] = str(path)
        try:
            obj = create(port_)
            p, skills = obj if isinstance(obj, tuple) else (obj, {})
            try:
                check(p.proc.pid != os.getpid(), 'same pid')
                yield p, skills
            finally:
                p.close()
                check(p.proc.poll() is not None, 'model process leaked')
        finally:
            if original is None:
                os.environ.pop('MILLI_POLICY_CONFIG', None)
            else:
                os.environ['MILLI_POLICY_CONFIG'] = original


for mode in ('direct', 'route', 'chunk'):
    with policy(mode) as (p, skills):
        h = Harness(Saved(), p, skills)
        h.reset(0)
        while not h.done:
            h.tick()
        k = 1 if mode == 'chunk' else 2
        check(h.steps == 2 and len(h.events) == k and h.hashes == digest, 'native Harness trace')
        check(
            all(
                v['policy'] == dict(direct='direct', route='hold', chunk='audit')[mode] for v in h.events
            ),
            'policy',
        )
        check(np.array_equal(np.stack(h.actlog), actions), 'action array')
        check(p.decision['skill_calls'] == (0 if mode == 'direct' else k), 'routing count')
        log['probes'].append(
            dict(
                mode=mode,
                queries=k,
                steps=h.steps,
                events=[x['planned'] for x in h.events],
                exact_actions=True,
                same_observation_chain=True,
            )
        )
        log.update(worker_python=p.decision['python'], worker_numpy=p.decision['numpy'])


with policy('digest') as (p, skills):
    checked = []
    for reset in (1, 2):
        p.reset()
        for o, want in zip(samples, digest):
            req = p.act(o)
            check(req.instruction == str(reset) + '/' + want, 'child byte or reset mismatch')
            skills[req.name].act(dict(o, subtask=req.instruction))
            if reset == 1:
                checked.append(want)
    log.update(worker_digests=checked, resets=reset)


def reject(label, fn, exc=ValueError, part=''):
    try:
        fn()
    except exc as e:
        if part and part not in str(e):
            raise
        log['denied'].append(label)
    else:
        raise AssertionError('accepted ' + label)


base = contract.public(port)
raw = samples[0]
for field, bad in [
    ('arm', 'panda'),
    ('task', 'other'),
    ('hz', 20),
    ('dim', 8),
    ('start', 'handoff'),
    ('profile', 'rgb'),
    ('action', 'delta_tool'),
    ('cameras', list(reversed(port.cameras))),
    ('calibration_sha256', '0' * 64),
]:
    cfg = dict(expected, match={**expected['match'], field: bad})
    reject('wrong ' + field, lambda: contract.match(base, cfg), ValueError, 'model mismatch: ' + field)

reject(
    'unmounted camera',
    lambda: contract.public(dataclasses.replace(port, cameras=['head', 'room'])),
    ValueError,
    'unregistered',
)
reject(
    'privileged socket leaked', lambda: contract.packet(base, 320, dict(raw, socket=np.zeros(7)), None)
)
reject(
    'unexpected third view',
    lambda: contract.packet(
        base, 320, dict(raw, images={**raw['images'], 'third': raw['images']['head']}), None
    ),
)
reject('RGB width', lambda: contract.packet(base, 640, raw, None))
reject(
    'future exposure', lambda: contract.packet(base, 320, dict(raw, exposure_s=np.array([1.0])), None)
)
reject('subtask on direct', lambda: contract.packet(base, 320, dict(raw, subtask='other'), None))
reject('duplicate key', lambda: wire.decode('{"a":1,"a":2}'))
reject('unbounded payload', lambda: wire.describe([['x', '<f8', [1024, 1024, 256]]], wire.MAX_BYTES))
reject('object payload', lambda: wire.describe([['x', '|O', [1]]], wire.MAX_BYTES))
a, b = socket.socketpair()
with a, b:
    a.sendall(struct.pack('!I', wire.MAX_HEADER + 1))
    reject('oversized header', lambda: wire.receive(b))

log['synthetic_profile_checks'] = []
for mode in ('rgb', 'proprio', 'state'):
    v = mode == 'rgb'
    mock = dataclasses.replace(port, profile=mode, calibration=None, cameras=port.cameras if v else [])
    q = contract.public(mock)
    cfg = dict(match=contract.signature(q))
    fields = {'instruction', 'time_s'}
    if v:
        fields |= {'exposure_s', 'images'}
        cfg['width'] = 320
    else:
        fields |= contract.PROPRIO
    x = {k: raw[k] for k in fields}
    if mode == 'state':
        reject('state without opt in', lambda: contract.match(q, cfg), ValueError, 'allow_state')
        cfg['allow_state'] = True
        x.update(plug=np.zeros(7), socket=np.zeros(7))
    reject(mode + ' reward', lambda: contract.packet(q, 320, dict(x, reward=np.zeros(1)), None))
    if v:
        reject('RGB with joints', lambda: contract.packet(q, 320, dict(x, q=raw['q']), None))
    with policy('digest', mock, cfg) as (p, skills):
        p.reset()
        req = p.act(x)
        check(req.instruction == '1/' + fingerprint(x), 'profile fields changed')
        skills[req.name].act(dict(x, subtask=req.instruction))
        log['synthetic_profile_checks'].append(mode)


# Deliberately synthetic fixtures, with distinct colors to catch left/right swaps.
task = 'electronics.ffc.flip_lock/v2'
mounts = ['head', 'left_wrist', 'right_wrist']
cal = dataclasses.replace(
    port.calibration,
    arm='ac',
    task=task,
    wrist='both',
    joints=[side + '_j' + str(i + 1) for side in ('left', 'right') for i in range(8)],
    calibration_type='synthetic',
    calibration_sha256='a' * 64,
)
dual = dataclasses.replace(
    port, arm='ac', task=task, calibration=cal, cameras=mounts, low=[-1] * 14, high=[1] * 14,
    control_hand='both',
)
mock_public = contract.public(dual)
dual_obs = {
    k: np.arange(n, dtype=np.float64) * 0.01
    for k, n in {
        'q': 12,
        'dq': 12,
        'tcp': 14,
        'gripper': 2,
        'target_gripper': 2,
        'finger_q': 4,
        'target_q': 12,
        'time_s': 1,
        'exposure_s': 1,
    }.items()
}
dual_obs.update(
    instruction='Synthetic packet',
    images={k: np.full((48, 64, 3), i * 80, np.uint8) for i, k in enumerate(mounts)},
)
reject(
    'single-arm grip in dual packet',
    lambda: contract.packet(mock_public, 64, dict(dual_obs, gripper=raw['gripper']), None),
)
with policy('digest', dual, dict(match=contract.signature(mock_public), width=64)) as (p, skills):
    p.reset()
    req = p.act(dual_obs)
    check(req.instruction == '1/' + fingerprint(dual_obs), 'dual packet changed')
    check(
        skills[req.name].act(dict(dual_obs, subtask=req.instruction)).shape == (14,), 'dual action shape'
    )
    log['synthetic_dual_fixture'] = {'cameras': mounts, 'action_dim': 14, 'fingerprint_match': True}


# A three-camera AC-One connector has one active action block. Swapping the
# selected arm must fail even when RGB-only observation keys are identical.
for hand, other, offset in [('left', 'right', 0), ('right', 'left', 8)]:
    name = 'industrial.rj45.port5/v1'
    half = dataclasses.replace(cal, task=name, wrist=hand + '_wrist',
                               joints=cal.joints[offset:offset + 8])
    one = dataclasses.replace(dual, task=name, control_hand=hand, calibration=half,
                              low=[-1] * 7, high=[1] * 7)
    pp = contract.public(one)
    pair = dataclasses.replace(one, cameras=['head', hand + '_wrist'])
    check(contract.public(pair)['control_hand'] == hand, 'active pair')
    reject('other wrist in legacy pair ' + hand,
           lambda: contract.public(dataclasses.replace(pair, cameras=['head', other + '_wrist'])))
    packed = dict(raw, images=dual_obs['images'])
    contract.packet(pp, 64, packed, None)
    with policy('digest', one, dict(match=contract.signature(pp), width=64)) as (p, skills):
        p.reset()
        req = p.act(packed)
        check(req.instruction == '1/' + fingerprint(packed), 'single-hand RGB packet changed')
        check(skills[req.name].act(dict(packed, subtask=req.instruction)).shape == (7,),
              'single-hand action width')
    reject('swapped ' + hand + ' joints',
           lambda: contract.public(dataclasses.replace(one, control_hand=other)))
    for mode in ('rgb', 'rgb_proprio', 'proprio'):
        active = one if mode == 'rgb_proprio' else dataclasses.replace(
            one, profile=mode, calibration=None, cameras=mounts if mode == 'rgb' else [])
        pp = contract.public(active)
        cfg = dict(match=dict(contract.signature(pp), control_hand=other), width=64)
        reject('wrong hand for ' + hand + ' ' + mode, lambda: contract.match(pp, cfg),
               ValueError, 'model mismatch: control_hand')


def invalid(mode):
    if mode == 'timeout':
        settings = {'timeout_s': 0.25}
    elif mode == 'slow_start':
        settings = {'startup_s': 0.5}
    else:
        settings = {}
    with policy(mode, opts=settings) as (p, skills):
        h = Harness(Saved(), p, skills)
        h.reset(0)
        h.predict()


for mode, part in (
    ('nan', 'bounds'),
    ('over', 'bounds'),
    ('short', 'dimension'),
    ('oversize', 'chunk'),
    ('unknown', 'skill'),
    ('nested', 'recursive'),
    ('toofew', 'chunk'),
):
    reject(mode, lambda: invalid(mode), ValueError, part)
for mode in ('timeout', 'slow_start', 'crash', 'exit'):
    reject(
        mode,
        lambda: invalid(mode),
        TimeoutError if 'time' in mode or 'slow' in mode else (EOFError, ConnectionResetError),
    )

log['rejections'] = len(log['denied'])
log['status'] = 'ok'
print(json.dumps(log, indent=2))
