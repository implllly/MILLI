"""Read MILLI episode evidence. This does not step a simulator or establish policy provenance."""

import hashlib
import json
import re
from zipfile import ZipFile

from engine.milli_robots import robot_digest
from schedule import (
    RUNNER,
    BUILD,
    RELEASE,
    CASE_FIELDS,
    checksum,
    load,
    parse,
    sha,
    require,
    canonical,
    run_options,
    sensors,
    routing,
)


def same(a, b, what):
    require(canonical(a) == canonical(b), 'inconsistent ' + what)


def archive(path, *, registered=False):
    import numpy as np

    with ZipFile(path) as z:
        files = ['actions', 'observations', 'rewards', 'events', 'report']
        require(sorted(z.namelist()) == sorted(x + '.npy' for x in files), 'invalid episode members')
    with np.load(path, allow_pickle=False) as z:
        report = parse(str(z['report']))
        acts = z['actions']
        rewards = z['rewards']
        obs = z['observations']
        events = parse(str(z['events']))
    n = report['steps']
    p = report['config']['protocol']
    require(type(n) is int and 0 < n <= p['horizon'], 'steps')
    require(
        acts.ndim == 2
        and acts.shape[0] == n
        and acts.shape[1] > 0
        and acts.dtype.str == '<f8'
        and np.isfinite(acts).all(),
        'actions',
    )
    require(
        rewards.shape == (n,) and rewards.dtype.str == '<f8' and np.isfinite(rewards).all(), 'rewards'
    )
    require(
        obs.shape == (n + 1,)
        and obs.dtype.str == '<U64'
        and all(re.fullmatch('[0-9a-f]{64}', v) for v in obs),
        'observation digest list',
    )
    h = hashlib.sha256(str((acts.shape, acts.dtype.str)).encode())
    h.update(acts.tobytes(order='C'))
    require(h.hexdigest() == report['action_sha256'], 'action hash')
    require(
        sha(json.dumps(tuple(map(str, obs))).encode()) == report['observation_chain'],
        'observation chain',
    )
    require(isinstance(events, list) and len(events) == report['queries'], 'query count')
    if registered:
        require('exposure_mode' not in report['config'] and 'exposure_ticks' not in report
                and all('deliveries' not in e for e in events),
                'registered scorecards require full exposures')
    tick = 0
    for e in events:
        q = e['planned']
        require(
            type(q) is int
            and 1 <= q <= p['maximum_chunk']
            and type(e['tick']) is int
            and e['tick'] == tick < n
            and e['hash'] == obs[tick],
            'chunk or query',
        )
        req = e['request']
        if req is None:
            require(e['policy'] == 'direct', 'dispatch')
        else:
            require(
                req['name'] == e['policy']
                and req['execute'] == q
                and isinstance(req['instruction'], str)
                and 1 <= len(req['instruction']) <= 768,
                'skill request',
            )
        tick += q
    require(tick >= n, 'action log extends beyond last query')
    if p['reward'] == 'sparse':
        require(not np.any(rewards[:-1]), 'unexpected intermediate reward')
        m = report['metrics']
        terminal = (
            m['inserted_and_retained']
            if report['config']['task'] == 'industrial.rj45.port5/v1'
            else m['strict']
        )
        require(float(rewards[-1]) == float(terminal) - int(bool(m.get('fault'))), 'sparse reward')
    return report, float(rewards[-1]), acts.shape[1]


def verdict(rep, last):
    m = rep['metrics']
    strict = m['strict']
    chk = (m.get('detail') or {}).get('checks') or {}
    require(
        type(strict) is bool and isinstance(chk, dict) and all(type(v) is bool for v in chk.values()),
        'strict verdict or checks',
    )
    require(
        not strict or (not m.get('fault') and chk and all(chk.values())),
        'positive with fault, missing or failed checks',
    )
    return dict(
        strict=strict,
        fault=m.get('fault') or '',
        failed=[k for k, v in chk.items() if not v],
        num_checks=len(chk),
        observed_checks=chk,
        terminal_reward=last,
        inserted_and_retained=m.get('inserted_and_retained'),
        feed_lift=m.get('feed_lift'),
        recorded_seconds=m.get('elapsed_s'),
        steps=rep['steps'],
        action_sha256=rep['action_sha256'],
        observation_chain=rep['observation_chain'],
    )


def inspect(path):
    report, last, dim = archive(path)
    return dict(
        scope='record only',
        physics_replayed=False,
        archive=checksum(path),
        task=report['config']['task'],
        seed=report['seed'],
        n_action=dim,
        **verdict(report, last),
    )


def case_config(r, p, cfg):
    same(cfg['task'], r['task'], 'task')
    expected = dict(**run_options(p, r), start=r['start'], cameras=sensors(p, r), reward='sparse')
    same(cfg['protocol'], expected, 'observation, cameras, action or budget')
    n = r['number']
    opt = dict(arm=r['arm'], precision='full')
    if n != 1:
        opt['variant'] = r['variant']
    if n in (13, 14):
        opt['choice'] = 'centre'
    if n in (18, 19, 20):
        opt['subarc'] = 3
    if n in (26, 27, 28, 29):
        opt['marking'] = 'color'
    actual = cfg['options'].copy()
    same(cfg.get('routing'), routing(p, r), 'action hand')
    key = 'layout_sha256' if p['hand'] == 'auto' else p['hand'] + '_layout_sha256'
    require(sha(actual.pop('layout').encode()) == r[key], 'fixture layout')
    same(actual, opt, 'mechanics, robot or variant')
    require(cfg.get('timer') == ('long-1' if r['seconds'] > 15 else None), 'task timer')


def run(folder, rows, protocol, release=RELEASE, visual_profile=None):
    launch = load(folder / 'launch.json')
    require(
        launch['runner'] == RUNNER and launch['release'] == release and launch['build'] == BUILD,
        'runner or release',
    )
    require(launch['budget'] == 'full-budget', 'diagnostic or reduced budget')
    require('exposure_mode' not in launch, 'registered scorecards require full exposures')
    require(launch['revision'] == protocol['revision'], 'robot revision')
    if visual_profile is not None:
        same(launch.get('visual_profile', 'legacy'), visual_profile, 'visual profile')
    require(type(launch['capture']) is bool, 'capture mode')
    method = launch['method']
    label = launch['label']
    require(
        isinstance(method, str)
        and method.count(':') == 1
        and all(v.isidentifier() for v in [*method.split(':')[0].split('.'), method.split(':')[1]])
        and isinstance(label, str)
        and label.strip(),
        'method or label',
    )
    key = launch['case']['key']
    require(key in rows, 'outside plan ' + key)
    r = rows[key]
    same(launch['case'], {k: r[k] for k in CASE_FIELDS}, 'launch case')
    same(launch['options'], run_options(protocol, r), 'launch options')
    route = routing(protocol, r)
    same({k: launch.get(k) for k in route}, route, 'hand selection')
    same(checksum(folder / 'interface.json'), launch['interface_sha'], 'interface digest')
    interface = load(folder / 'interface.json')
    same(interface['version'], protocol['revision'], 'robot interface')
    same(interface['arm'], r['arm'], 'robot ID')
    same(interface['calibration']['robot_sha256'], robot_digest(r['arm']), 'robot model')
    same(interface['control_hand'], route['control_hand'], 'controlled joints')
    same(interface['cameras'], sensors(protocol, r), 'interface cameras')
    submitted = load(folder / 'result.json')
    require('exposure_mode' not in submitted, 'registered scorecards require full exposures')
    same(submitted['launch_sha'], checksum(folder / 'launch.json'), 'launch hash')
    same({k: submitted[k] for k in launch}, launch, 'launch copy')
    f = folder / 'episode.npz'
    digest = checksum(f)
    same(submitted['archive'], digest, 'archive hash')
    rep, last, dimension = archive(f, registered=True)
    same(rep, load(folder / 'report.json'), 'native report copy')
    same(rep['seed'], r['seed'], 'seed')
    case_config(r, protocol, rep['config'])
    result = verdict(rep, last)
    require(rep['steps'] == launch['options']['horizon'] or result['fault'], 'unexplained early stop')
    same({k: submitted[k] for k in result}, result, 'reported outcome')
    same(submitted['n_action'], dimension, 'action width')
    same(len(interface['low']), dimension, 'interface action width')
    same(len(interface['high']), dimension, 'interface action width')
    same(submitted['cameras'], sensors(protocol, r), 'sensor list')
    if r['number'] == 5:
        require(
            sha(submitted['instruction'].encode()) == r[protocol['language'] + '_instruction'],
            'M3 instruction',
        )
    if launch['capture']:
        note = submitted['recording']
        same(note['file'], 'observations.h5', 'capture name')
        same(note['sha256'], checksum(folder / 'observations.h5'), 'recording hash')
        same(note['action_count'], rep['steps'], 'capture actions')
        same(note['observation_count'], rep['steps'] + 1, 'capture observations')
    receipt = folder / 'audit.json'
    if receipt.exists():
        expected = dict(
            verified=True,
            control_hand=route['control_hand'],
            cameras=interface['cameras'],
            case=key,
            hash=digest,
            steps=rep['steps'],
            budget=launch['budget'],
            strict=result['strict'],
        )
        same(load(receipt), expected, 'supplied audit receipt')
    return dict(key=key, method=method, label=label, archive=digest, receipt=receipt.exists(), **result)


def collect(root, rows, protocol, receipts=False, release=RELEASE, visual_profile=None):
    require(root.is_dir(), 'runs directory missing')
    if (root / 'records' / 'plan.json').is_file():
        from milli_eval.bundle import plan_at
        from milli_eval.common import local
        jobs = plan_at(root)['cases']
        require(all(j['track'] == 'fixed' for j in jobs), 'select one fixed-only variant')
        require(len({j['variant'] for j in jobs}) == 1, 'select records/raw/VARIANT for each method')
        root = local(root, 'records/raw/' + jobs[0]['variant'])
    expected = {r['key']: r for r in rows}
    results = {}
    method = None
    seen = set()
    for folder in sorted(root.iterdir()):
        if folder.name.startswith('.') and not folder.is_dir():
            continue
        require(
            folder.is_dir() and not folder.is_symlink(), 'use one subdirectory per run: ' + folder.name
        )
        try:
            if (folder / 'records' / 'plan.json').is_file():
                from milli_eval.route import episode_path
                folder = episode_path(folder)
            v = run(folder, expected, protocol, release, visual_profile)
            k = v['key']
            require(k not in results and v['archive'] not in seen, 'duplicate case or archive ' + k)
            require(not receipts or v['receipt'], 'missing audit receipt audit.json')
            current = (v['method'], v['label'])
            require(method is None or method == current, 'mixed method or label')
            method = current
            seen.add(v['archive'])
            results[k] = v
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
            raise ValueError(folder.name + ': ' + str(exc)) from exc
    return results
