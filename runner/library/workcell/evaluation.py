"""Score public archives without silently dropping failures or unattempted rows.

Audit reconstructs the scheduled environment, checks action and observation
digests and steps the archived commands. Replay cannot establish how an
external method obtained its inputs. Use process isolation for untrusted agents.
"""

from collections import defaultdict
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

import numpy as np
from precisionbench.core import hash_array, fingerprint
from . import index


@dataclass(frozen=True)
class Result:
    key: str
    access: str
    protocol: str
    strict: bool
    steps: int
    seconds: float
    fault: str
    archive_sha256: str


def contract(spec):
    p = spec['protocol']
    # Sensor profiles can differ across carriers. Verify exact names
    # against the actual instance in audit(). Compare sampling settings here.
    kept = ('observation', 'command', 'hz', 'horizon', 'maximum_chunk', 'language', 'reward', 'start')
    if p['observation'] in ('rgb_proprio', 'rgb'):
        kept += ('width', 'samples', 'stride')
    comparison = {k: p[k] for k in kept}
    if 'exposure_mode' in spec:
        comparison['exposure_mode'] = spec['exposure_mode']
    if 'routing' in spec:
        comparison['hand'] = spec['routing']['hand']
        comparison['views'] = spec['routing']['views']
    return json.dumps(comparison, sort_keys=True, separators=(',', ':'))


def check(ok, field):
    if not ok:
        raise ValueError('mismatched ' + field)


def read(path):
    with np.load(path, allow_pickle=False) as pack:
        data = json.loads(str(pack['report']))
        sequence = pack['actions']
        obs = pack['observations']
        rewards = pack['rewards']
    check(hash_array(sequence) == data['action_sha256'], 'actions')
    check(len(sequence) == data['steps'] and len(sequence) == len(rewards) == len(obs) - 1, 'length')
    check(fingerprint(tuple(map(str, obs))) == data['observation_chain'], 'observation chain')
    check(
        sequence.dtype == np.float64 and np.isfinite(sequence).all() and np.isfinite(rewards).all(),
        'numbers',
    )
    return data, sequence, obs, rewards


def audit(trial, path, *, hand=None, interface=None):
    """Strict same-build native replay. No metric is imported on trust."""
    check(index().get(trial.key) == trial and trial.usable, 'trial')
    path = Path(path)
    data, actions, observations, rewards = read(path)
    config = data['config']
    p = config['protocol']
    check(data['seed'] == trial.seed and config['task'] == trial.task, 'seed or task')
    check(config['options']['arm'] == trial.arm and p['start'] == trial.start, 'arm or start')
    check(p['command'] != 'policy_local' and p['reward'] == 'sparse', 'public control contract')
    kwargs = {
        k: p[k]
        for k in (
            'hz',
            'horizon',
            'width',
            'samples',
            'stride',
            'maximum_chunk',
            'language',
            'render_threads',
        )
    }
    if hand is None:
        hand = config['routing']['hand']
    env = trial.open(p['observation'], p['command'], hand=hand, views=config['routing']['views'], **kwargs)
    try:
        if 'exposure_mode' in config:
            from demand import replay_episode
            env = replay_episode(env, data, path)
        if interface is not None:
            from dataclasses import asdict
            check(json.loads(json.dumps(asdict(env.interface()))) == interface, 'policy interface')
        o, _ = env.reset(seed=trial.seed)
        check(
            json.loads(json.dumps(env.specification())) == config, 'scheduled layout, variant or camera'
        )
        check(fingerprint(o) == observations[0], 'initial observation')
        check(
            0 < len(actions) <= p['horizon'] and actions.shape[1:] == env.action_space.shape,
            'action shape',
        )
        for i, u in enumerate(actions):
            check(env.action_space.contains(u), 'control bounds')
            o, r, t, tr, _ = env.step(u)
            check(r == rewards[i] and bool(t or tr) == (i + 1 == len(actions)), 'termination or reward')
            check(fingerprint(o) == observations[i + 1], 'observation at step ' + str(i + 1))
        fresh = env.report()
        check(json.loads(json.dumps(fresh, allow_nan=False)) == data['metrics'], 'physical outcome')
        return Result(
            trial.key,
            p['observation'],
            contract(config),
            bool(fresh['strict']),
            len(actions),
            float(o['time_s'][0]),
            str(fresh.get('fault') or ''),
            hashlib.sha256(path.read_bytes()).hexdigest(),
        )
    finally:
        env.close()


def _portion(n, k, x):
    missing = n - k
    return dict(
        planned=n,
        submitted=k,
        missing=missing,
        passed=x,
        failed=k - x,
        rate=(x / n if n and not missing else None),
        bounds=(x / n, (x + missing) / n) if n else None,
    )


def aggregate(schedule, results):
    """Use the schedule as the denominator. No rate for incomplete submissions."""
    catalogue = index()
    check(
        len(schedule) > 0 and all(catalogue.get(k) == v and v.usable for k, v in schedule.items()),
        'submission plan',
    )
    seen = {}
    digests = set()
    groups = defaultdict(list)
    for r in results:
        check(isinstance(r, Result) and r.key in schedule and r.key not in seen, 'result key')
        check(r.archive_sha256 not in digests, 'duplicate archive')
        check(r.access == json.loads(r.protocol)['observation'], 'access level')
        digests.add(r.archive_sha256)
        seen[r.key] = r
    for k, row in schedule.items():
        # Keep material conditions, nominal tests, stress tests and fault challenges apart.
        condition = row.variant if row.track != 'base' or row.split == 'stress' else 'default'
        groups[(row.track, row.task, row.arm, row.split, row.profile, condition)].append(k)
    rows = []
    for g, keys in sorted(groups.items()):
        subset = [seen[k] for k in keys if k in seen]
        protocols = {x.protocol for x in subset}
        check(len(protocols) <= 1, 'mixed inputs or control budgets')
        record = dict(zip(['track', 'task', 'arm', 'split', 'layout_family', 'condition'], g))
        record.update(protocol=json.loads(next(iter(protocols))) if protocols else None)
        if g[3] == 'fault':
            # A passive failure on a bad component is not a correct diagnosis.
            record.update(
                planned=len(keys),
                submitted=len(subset),
                missing=len(keys) - len(subset),
                invalid_assemblies_accepted=sum(int(x.strict) for x in subset),
            )
        else:
            record.update(_portion(len(keys), len(subset), sum(int(x.strict) for x in subset)))
        rows.append(record)
    return rows


def paired(schedule, first, second):
    """Exact paired counts for a single cohort. No assumption of independent robot copies."""
    a, b = list(first), list(second)
    aggregate(schedule, a)
    aggregate(schedule, b)
    check(all(row.role == 'matched' for row in schedule.values()), 'nonmatched comparison')
    check(len({(v.task, v.arm, v.profile) for v in schedule.values()}) == 1, 'multiple cohorts')
    check(len({v.physical_group for v in schedule.values()}) == len(schedule), 'duplicate fixtures')
    check(len(a) == len(b) == len(schedule), 'incomplete pairing')
    check(len({q.protocol for q in a + b}) == 1, 'unequal protocols')
    x = {v.key: v.strict for v in a}
    y = {v.key: v.strict for v in b}
    signs = np.array([int(x[k]) - int(y[k]) for k in schedule], int)
    return dict(
        pairs=len(x),
        first_only=int((signs == 1).sum()),
        second_only=int((signs == -1).sum()),
        both_pass=sum(bool(x[k] and y[k]) for k in x),
        both_fail=sum(not x[k] and not y[k] for k in x),
        mean_delta=float(signs.mean()),
    )
