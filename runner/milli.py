"""MILLI. Use workcell as the simulator, separate delivered rewards from the strict verdict."""

import argparse
from dataclasses import asdict
import csv
import hashlib
import os
import sys
import json
import time
from pathlib import Path

CORE_VERSION = 'milli-1.3.0'
VERSION = CORE_VERSION
# An old release is accepted only for replay with its original physical chain.
PRE_REGISTRY = '30620c109f709521e6700514692ddc3902dd909e9c2296e753c74258d0c6d6d0'
PRE_EXPORT = '23eaaf3bf6fe9c387612058a482d6d129094ce5d8158cd85c19d3ae0be58be76'
PRE_RENDER_THREADS = 'a5370aa2d9cd9f3a9ff55ae7a66f87875d1355e0dddccc0dff06a888073d777a'
PRE_DEMAND = 'd5311dd646dd1da90ea9b4febe36ef3e9e527f7d1b33329661aaa9c789f2c41e'
# Grus comparison recordings use v1 before additional replay checks.
DEMAND_PREVIEW = '3f10f991bb6b956dd1a87211bfbf7ee889266fcc2f9b6ef6abf527c6f6416e3a'
PREVIOUS = ('milli-1.0.0', 'b5b622779cd35b08df13f613f2e0b2cde77c6ceb29ed827b6847a60c21c92a0d')
BUILD = '66a3bdee43a6bea00d2e7b9bb9d897c8b6d6614ac0a0ea6286c504ef55efbc57'
OLD = '9c01256532a79ca7ed4c149753cb1d503a1dbc16e39fbda039eb97f15fb29262'
NEW = '8f594034ab4b75ba1ec518c41ca57078d3532dd01262bb1bebbd67f9076e9642'
HERE = Path(__file__).resolve().parent


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def load(p):
    return json.loads(p.read_bytes())


def read(p):
    with p.open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def write(p, obj):
    with p.open('x', encoding='utf-8') as f:
        json.dump(obj, f, indent=2, ensure_ascii=False, allow_nan=False)


def require(test, msg):
    if not test:
        raise ValueError(msg)


CAPABILITIES = ('mounting', 'insertion', 'locking', 'loosening', 'inspection')


def station(args):
    sites = load(HERE / 'data/stations.json')
    if not args.number:
        for n, v in sites.items():
            if not args.arm or args.arm in v['arms']:
                print(
                    f'{int(n):02}',
                    v['title'],
                    ' / '.join(t['title'] for t in v['tasks']),
                    ', '.join(v['arms']),
                )
        return
    s = sites[str(args.number)]
    require(not args.arm or args.arm in s['arms'], 'no registered configurations for that robot here')
    print(s['title'], s['use'])
    print(s['contact'])
    print('仿真范围', s['scope'])
    support = read(HERE / 'data/MILLI-v1.0-robots.csv')
    for t in s['tasks']:
        print(f'{t["number"]:02}', t['title'], ', '.join(t['tags']), t['id'])
    for arm, shot in s['arms'].items():
        if args.arm and arm != args.arm:
            continue
        label = {'ac': 'AC-One', 'piper': 'PiPER', 'l5': 'L5', 'panda': 'Panda'}[arm]
        active = [r for r in support if r['本体'] == label and int(r['工位号']) == s['id']]
        print(
            label,
            shot['mount'],
            '可启动',
            sum(int(r['可启动']) for r in active),
            '排除',
            sum(int(r['排除']) for r in active),
        )
        for name in ['基础相机', '扩展相机']:
            for optics in dict.fromkeys(r[name] for r in active if r[name]):
                print(' ', name, '按任务', optics)
        print('  图示', shot['key'] or '独立种子 ' + str(shot['seed']), ' + '.join(shot['frames']))
    print('https://milli-project.github.io/?lang=zh#workcells/' + str(s['id']) +
          '/0/' + (args.arm or 'ac') + '/head')


def cameras(args):
    key = key_for(args.key)
    r = catalog()[1][key]
    print(
        json.dumps(
            dict(
                key=key,
                task=r['task'],
                arm=r['arm'],
                sensors_for_rgb=r['rgb_sensors'].split(' + '),
                control_hand=r['control_hand'],
                available_hands=r['available_hands'].split(),
                start=r['start'],
                split=r['split'],
            ),
            indent=1,
        )
    )


def example(args):
    key = f'{args.number:02}'
    d = load(HERE / 'examples/examples.json')[key]
    r = d['reference']
    n = d['negative']
    if args.json:
        print(json.dumps(n if args.failure else d, indent=1, ensure_ascii=False))
        return
    print(key, r['工位'], r['任务'], d['task'])
    if not args.failure:
        print('固定参考动作 · AC-One', r['起点'], '指令数', r['指令数'], '严格判定', r['严格判定'])
        print('逐项检查', r['通过子项'] + '/' + r['子项数'], r['未通过'])
        print('动作存档', 'examples/' + d['archive'])
    print('反例', n['type'], n['key'], n['note'])
    print('原记录摘录', 'examples/' + d['failure_file'])
    if n.get('command_file'):
        print('截段指令', 'examples/' + n['command_file'])
    if args.failure:
        print(json.dumps(n['failed_record'], indent=1, ensure_ascii=False))
    print('历史记录只供诊断，不计为方法测试成绩。')


def catalog():
    tasks = {t['task_id']: t for t in read(HERE / 'data/dimensions.csv')}
    rows = {r['key']: r for r in read(HERE / 'data/index.csv')}
    require(len(tasks) == 33 and len(rows) == 948, 'catalog size')
    for row in rows.values():
        t = tasks[row['task']]
        row['number'] = int(t['task_number'])
        row['workcell_zh'] = t['workcell_zh']
        row['task_zh'] = t['task_zh']
    groups = read(HERE / 'data/MILLI-starts-388.csv')
    joined = {}
    for g in groups:
        items = g['配置编号'].split(' / ')
        require(len(items) == int(g['共享任务数']), 'incomplete start')
        for item in items:
            key = 'base/' + item
            require(key in rows and key not in joined, 'start key mismatch')
            r = rows[key]
            require(
                (r['station'], r['arm'], r['seed'], r['start'], r['profile'], r['variant'], r['split'])
                == tuple(g[k] for k in ('工位号', '本体', '种子', '起点', '布局', '变体', '分组')),
                'bad grouping ' + key,
            )
            joined[key] = g['初态编号']
    require(
        len(groups) == 388
        and len(set(joined.values())) == 388
        and set(joined) == {k for k, r in rows.items() if r['track'] == 'base'},
        'base group coverage',
    )
    for key, r in rows.items():
        r['base_group'] = joined.get(key, '')
    optics = read(HERE / 'data/camera-map.csv')
    require(len(optics) == len(rows) and {r['key'] for r in optics} == set(rows), 'camera map')
    for c in optics:
        r = rows[c['key']]
        require(
            all(
                r[k] == c[k]
                for k in ('arm', 'track', 'split', 'seed', 'start', 'profile', 'variant', 'exclusion')
            ),
            'camera routing',
        )
        require(bool(c['sensors']) == bool(not r['exclusion']), 'excluded camera')
        if not r['exclusion'] and r['arm'] == 'ac':
            require(c['sensors'] == 'head + left_wrist + right_wrist', 'AC-One camera rig')
        require(bool(c['control_hand']) == bool(not r['exclusion']), 'missing action registration')
        if c['control_hand']:
            require(c['control_hand'] in c['available_hands'].split(), 'unknown default hand')
        r.update(rgb_sensors=c['sensors'], control_hand=c['control_hand'],
                 available_hands=c['available_hands'])
    return tasks, rows


def starts(args):
    _, rows = catalog()
    count = total = 0
    for g in read(HERE / 'data/MILLI-starts-388.csv'):
        if args.station and int(g['工位号']) != args.station:
            continue
        if args.arm and g['本体'] != args.arm:
            continue
        if args.split and g['分组'] != args.split:
            continue
        if args.group and g['初态编号'] != args.group:
            continue
        items = [rows['base/' + k] for k in g['配置编号'].split(' / ')]
        if args.number and all(r['number'] != args.number for r in items):
            continue
        print(
            g['初态编号'],
            g['工位'],
            g['本体'],
            g['起点'],
            g['分组'],
            g['种子'],
            g['布局'],
            g['变体'],
            g['配置编号'],
        )
        count += 1
        total += len(items)
    require(count > 0, 'no matching base groups')
    print('base groups', count, 'all base configurations sharing those groups', total)


def criteria(args):
    examples = read(HERE / 'data/MILLI-verdict-738.csv')
    sample = [
        r for r in examples if int(r['编号']) == args.number and r['参考动作'].split('-')[-1] == args.arm
    ]
    require(sample, 'no reference tape for requested pair')
    print(sample[0]['任务ID'], sample[0]['工位'], sample[0]['任务'], sample[0]['本体'])
    print('Original reference', sample[0]['参考动作'], sample[0]['整条动作'])
    for r in sample:
        print(r['原生检查键'], r['条件简述'], r['此项'])
    print('Source', sample[0]['评分源码'])
    print('Original captured keys. The simulator computes the verdict on new actions.')


def select(args):
    tasks, rows = catalog()
    selected = []
    for r in rows.values():
        if args.number and r['number'] != args.number:
            continue
        if args.arm and r['arm'] != args.arm:
            continue
        if args.split and r['split'] != args.split:
            continue
        if args.capability and tasks[r['task']][args.capability] != '1':
            continue
        if args.track and r['track'] != args.track:
            continue
        if not args.excluded and r['exclusion']:
            continue
        selected.append(r)
    require(selected, 'no matching rows')
    return tasks, selected


def overview(args):
    tasks, sel = select(args)
    if args.command == 'tasks':
        for name, t in tasks.items():
            chosen = [r for r in sel if r['task'] == name]
            if not chosen:
                continue
            active = [r for r in chosen if not r['exclusion']]
            print(
                f'{int(t["task_number"]):02}  {t["workcell_zh"]}  {t["task_zh"]}  '
                + ' '.join(sorted({r['arm'] for r in active})),
                len(active),
                name,
            )
    elif args.output:
        with args.output.open('x', encoding='utf-8-sig', newline='') as file:
            w = csv.DictWriter(file, fieldnames=list(sel[0]))
            w.writeheader()
            w.writerows(sel)
    else:
        for r in sel:
            print(r['key'], r['task_zh'], r['start'], r['split'], r['variant'], r['exclusion'] or '')
    print('selected', len(sel), 'runnable', sum(not x['exclusion'] for x in sel))


def key_for(k):
    _, rows = catalog()
    if k not in rows:
        k = 'base/' + k
    require(k in rows, 'unknown key')
    require(not rows[k]['exclusion'], 'layout unavailable: ' + rows[k]['exclusion'])
    return k


def init(path, original):
    """The overlay only changes the two-language M3 feed instruction order."""
    p = path.resolve()
    require(
        sha(p / 'workcell.json') == BUILD and sha(p / 'precisionbench/fasten.py') == OLD,
        'need workcellTest04 or the matching Workcell 2.0 build',
    )
    os.chdir(p)
    sys.path[:0] = [str(HERE / 'library'), str(p), str(HERE / 'methods')]
    if not original:
        overlay = HERE / 'instruction_patch'
        rev = load(overlay / 'revision.json')
        require(
            rev['build'] == BUILD and rev['old'] == OLD and rev['files']['fasten.py'] == NEW,
            'instruction release',
        )
        for file, expected in rev['files'].items():
            active = overlay / 'precisionbench' / file
            require(sha(active) == expected, 'bad overlay ' + file)
            if file != 'fasten.py':
                require(sha(p / 'precisionbench' / file) == expected, 'mismatched source ' + file)
        sys.path.insert(0, str(overlay))
    from precisionbench import fasten
    import workcell

    require(sha(Path(fasten.__file__)) == (OLD if original else NEW), 'module path mismatch')
    require(workcell.VERSION == 'workcell-2.0', 'workcell version')
    return workcell


def names(row):
    return {
        k: row[k]
        for k in (
            'key',
            'task',
            'number',
            'base_group',
            'workcell_zh',
            'task_zh',
            'arm',
            'split',
            'profile',
            'variant',
            'start',
        )
    }


def result(report, rew):
    m = report['metrics']
    detail = m.get('detail') or {}
    checks = detail.get('checks') or {}
    strict = m['strict']
    require(type(strict) is bool, 'missing native verdict')
    if strict:
        require(not m.get('fault') and all(checks.values()), 'conflicting strict result')
    return dict(
        strict=strict,
        fault=m.get('fault') or '',
        failed=[k for k, v in checks.items() if not v],
        num_checks=len(checks),
        observed_checks=checks,
        terminal_reward=float(rew),
        inserted_and_retained=m.get('inserted_and_retained'),
        feed_lift=m.get('feed_lift'),
        recorded_seconds=m.get('elapsed_s'),
        steps=report['steps'],
        action_sha256=report['action_sha256'],
        observation_chain=report['observation_chain'],
    )


def summarize(args):
    import numpy as np

    with np.load(args.episode, allow_pickle=False) as f:
        rep = json.loads(str(f['report']))
        rew = f['rewards'][-1]
    print(
        json.dumps(
            dict(record_only=True, task=rep['config']['task'], **result(rep, rew)),
            indent=1,
            ensure_ascii=False,
        )
    )


def run(args):
    key = key_for(args.key)
    dest = args.output.resolve()
    if args.plugins:
        sys.path.append(str(args.plugins.resolve()))
    root = args.workcell
    row = catalog()[1][key]
    wc = init(root, args.original)
    import precisionbench as pb
    from precisionbench.evaluation import factory, seconds

    t = wc.index()[key]
    require(
        t.usable and t.task == row['task'] and str(t.seed) == row['seed'] and t.arm == row['arm'],
        'catalog/instance mismatch',
    )
    require(args.frames >= 0, 'nonnegative probe length')
    require(args.frames <= seconds(t) * args.hz, 'probe exceeds registered time allowance')
    opts = dict(
        observation=args.observation,
        command=args.action,
        hz=args.hz,
        language=args.language,
        maximum_chunk=args.chunk,
        width=args.width,
        samples=args.samples,
        stride=args.stride,
        render_threads=getattr(args, 'render_threads', 1),
        horizon=args.frames or seconds(t) * args.hz,
    )
    if args.agent in ('hold', 'route'):
        require(args.frames > 0, 'stationary demos require --frames')
    opts_note = 'diagnostic' if args.frames else 'full-budget'
    if args.agent == 'wrist_tray:make':
        require(
            row['number'] == 29 and t.track == 'base' and not args.frames,
            'use task 29 with no diagnostic cutoff',
        )
        require(
            args.width == 640
            and args.hz == 1000
            and args.samples == 8
            and args.stride == 7665
            and args.observation == 'rgb_proprio'
            and args.action == 'joint'
            and args.chunk == 24,
            'use the slide settings in README',
        )
        opts['horizon'] = 7665
        opts_note = 'one-frame-slide-7665'
    require(args.hand == 'auto' or args.hand in row['available_hands'].split(),
            f"{key} cannot use {args.hand}. Available control: {row['available_hands']}. "
            "No hand substitution or episode.")
    require(not dest.exists(), 'output directory already exists')
    tag = dict(
        runner=VERSION,
        revision='original' if args.original else 'instruction-1',
        build=BUILD,
        release=sha(HERE / 'inventory.json'),
        case=names(row),
        budget=opts_note,
        options=opts,
        method=args.agent,
        label=args.label,
        capture=bool(args.record),
    )
    st = time.monotonic()
    e = t.open(hand=args.hand, **opts)
    stream = None
    try:
        interface = e.interface()
        expected = row['control_hand'] if args.hand == 'auto' else args.hand
        require(interface.control_hand == expected, 'actuator chain disagrees with registry')
        sensors = row['rgb_sensors'].split(' + ') if args.observation.startswith('rgb') else []
        require(list(interface.cameras) == sensors, 'camera rig disagrees with registry')
        from milli_eval.capture import attach, policy_interface, policy_session
        candidate = factory(args.agent)(policy_interface(interface, args))
        dest.mkdir(parents=True, exist_ok=False)
        write(dest / 'interface.json', asdict(interface))
        tag.update(hand=args.hand, control_hand=interface.control_hand,
                   interface_sha=sha(dest / 'interface.json'))
        if getattr(args, 'on_demand', False):
            from demand import MODE, DemandHarness
            tag['exposure_mode'] = MODE
        write(dest / 'launch.json', tag)
        fn, skills = candidate if isinstance(candidate, tuple) else (candidate, None)
        if args.record:
            from capture import Stream

            stream = Stream(e, dest, interface, tag)
            stream, fn, skills = attach(stream, fn, skills, interface, args)
        if 'exposure_mode' in tag:
            h = DemandHarness(e, stream, fn, skills)
        else:
            h = pb.Harness(stream if stream is not None else e, fn, skills=skills)
        with policy_session(fn):
            report = h.run(t.seed, save=dest / 'episode.npz')
        outcome = result(report, h.rewards[-1])
        o = h.current
        require(not o.get('images') or set(o['images']) == set(e.protocol.cameras), 'wrong sensors')
        obs = dict(
            instruction=o['instruction'],
            cameras=list(e.protocol.cameras),
            n_action=e.action_space.shape[0],
        )
        if hasattr(fn, 'decision'):
            obs['decision'] = fn.decision
        if stream is not None:
            obs['recording'] = stream.finish(dest, outcome['strict'])
    finally:
        if stream is not None:
            stream.close()
        e.close()
    write(dest / 'report.json', report)
    digest = sha(dest / 'episode.npz')
    value = dict(
        **tag,
        **outcome,
        **obs,
        archive=digest,
        elapsed=time.monotonic() - st,
        launch_sha=sha(dest / 'launch.json'),
    )
    write(dest / 'result.json', value)
    return value


def inspect_capture(args):
    from capture import check_file

    print(json.dumps(check_file(args.directory), indent=1))


def audit(args):
    dest = args.directory.resolve()
    launch = load(dest / 'launch.json')
    r = load(dest / 'result.json')
    require(launch['revision'] in ('instruction-1', 'original'), 'unrecognized revision')
    current = (VERSION, sha(HERE / 'inventory.json'))
    previous = (PREVIOUS[0] + VERSION.removeprefix(CORE_VERSION), PREVIOUS[1])
    identity = (launch['runner'], launch['release'])
    require(identity in (current, previous, (VERSION, PRE_REGISTRY), (VERSION, PRE_EXPORT), (VERSION, PRE_RENDER_THREADS),
                         (VERSION, PRE_DEMAND), (VERSION, DEMAND_PREVIEW))
            and launch['build'] == BUILD, 'other runner version')
    legacy = identity == previous
    interface = None
    if not legacy:
        require(sha(dest / 'interface.json') == launch['interface_sha'], 'interface digest')
        interface = load(dest / 'interface.json')
        require(launch['control_hand'] == interface['control_hand'] and
                r['cameras'] == interface['cameras'], 'action chain or camera registration')
    require(
        r['launch_sha'] == sha(dest / 'launch.json') and all(r[k] == v for k, v in launch.items()),
        'run metadata',
    )
    wc = init(args.workcell, launch['revision'] == 'original')
    from workcell.evaluation import audit as native, read as archive

    f = dest / 'episode.npz'
    require(sha(f) == r['archive'], 'archive integrity')
    record, _, _, rew = archive(f)
    require(launch.get('exposure_mode') == record['config'].get('exposure_mode') and
            ('exposure_mode' not in launch or launch['capture'] is True), 'exposure mode')
    require(record == load(dest / 'report.json'), 'mismatched native report')
    require(
        all(record['config']['protocol'][k] == v for k, v in launch['options'].items()),
        'protocol mismatch',
    )
    require(all(r[k] == v for k, v in result(record, rew[-1]).items()), 'published verdict')
    if launch.get('capture'):
        from capture import check_file

        check_file(dest)
    k = launch['case']['key']
    require(names(catalog()[1][k]) == launch['case'], 'submitted case')
    v = native(wc.index()[k], f, hand='auto' if legacy else launch['hand'],
               legacy=legacy, interface=interface)
    print(
        json.dumps(
            dict(
                verified=True,
                legacy=legacy,
                control_hand=None if legacy else interface['control_hand'],
                cameras=r['cameras'],
                strict=v.strict,
                case=k,
                budget=launch['budget'],
                steps=v.steps,
                hash=v.archive_sha256,
            )
        )
    )


def main():
    if not __debug__:
        raise RuntimeError('enable native assertions')
    for name in ('OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'OMP_NUM_THREADS', 'NUMEXPR_NUM_THREADS'):
        os.environ[name] = '1'
    os.umask(0o077)
    os.environ['CUDA_VISIBLE_DEVICES'] = ''
    p = argparse.ArgumentParser(description='MILLI workcell driver for trusted in-process policies')
    subs = p.add_subparsers(required=True, dest='command')
    s = subs.add_parser('station', help='list the workstations or examine one in detail')
    s.add_argument('number', nargs='?', type=int, choices=range(1, 16))
    s.add_argument('--arm', choices=('ac', 'piper', 'l5', 'panda'))
    s.set_defaults(fn=station)
    g = subs.add_parser(
        'cameras', help='actual mounted camera names by registered key, for RGB observations'
    )
    g.add_argument('key')
    g.set_defaults(fn=cameras)
    z = subs.add_parser(
        'example', help='inspect a historical archive and an independently identified rejection'
    )
    z.add_argument('number', type=int, choices=range(1, 34))
    z.add_argument('--failure', action='store_true')
    z.add_argument('--json', action='store_true')
    z.set_defaults(fn=example)
    for code in ('tasks', 'cases'):
        a = subs.add_parser(code)
        a.add_argument('--number', type=int, choices=range(1, 34))
        a.add_argument('--track', choices=('base', 'usb', 'icsp'))
        a.add_argument('--split')
        a.add_argument('--arm', choices=('piper', 'ac', 'l5', 'panda'))
        a.add_argument('--capability', choices=CAPABILITIES)
        a.add_argument('--excluded', action='store_true')
        if code == 'cases':
            a.add_argument('--output', type=Path)
        a.set_defaults(fn=overview)
    a = subs.add_parser('starts', help='grouped public starts and their shared task keys')
    a.add_argument('--station', type=int, choices=range(1, 16))
    a.add_argument('--number', type=int, choices=range(1, 34))
    a.add_argument('--arm', choices=('piper', 'ac', 'l5', 'panda'))
    a.add_argument('--split')
    a.add_argument('--group', type=str.upper)
    a.set_defaults(fn=starts)
    a = subs.add_parser('criteria', help='explain individual checks on the original references')
    a.add_argument('number', type=int, choices=range(1, 34))
    a.add_argument('--arm', choices=('piper', 'ac', 'l5', 'panda'), default='ac')
    a.set_defaults(fn=criteria)
    a = subs.add_parser('run')
    a.add_argument('key')
    a.add_argument('output', type=Path)
    a.add_argument('--original', action='store_true', help='use the original wording for M3 drive')
    a.add_argument('--hand', default='auto', choices=('auto', 'left', 'right'),
                   help='select an AC-One actuator chain at the registered layout. Does not select cameras')
    a.add_argument('--agent', required=True, help='module:factory, hold or route')
    a.add_argument('--plugins', type=Path, help='path for trusted agent modules')
    a.add_argument('--label', default='local')
    a.add_argument(
        '--record', action='store_true', help='store authorized observations and actions as HDF5'
    )
    a.add_argument(
        '--frames', type=int, default=0, help='short diagnostic only, steps of the control clock'
    )
    a.add_argument(
        '--observation', default='proprio', choices=('rgb', 'rgb_proprio', 'proprio', 'state')
    )
    a.add_argument(
        '--action', default='joint', choices=('joint', 'pose_base', 'delta_base', 'delta_tool')
    )
    a.add_argument('--language', default='zh', choices=('zh', 'en'))
    for name, initial in [('hz', 20), ('samples', 4), ('width', 320), ('stride', 1), ('chunk', 12)]:
        a.add_argument('--' + name, type=int, default=initial)
    from milli_eval.cli import add_media, add_render_threads, single
    add_render_threads(a)
    add_media(a)
    a.set_defaults(fn=lambda args: print(json.dumps(single(args, "fixed", run), indent=1, ensure_ascii=False)))
    c = subs.add_parser('record-info', help='read capture without simulating')
    c.add_argument('directory', type=Path)
    c.set_defaults(fn=inspect_capture)
    b = subs.add_parser('audit')
    b.add_argument('directory', type=Path)
    b.set_defaults(fn=audit)
    for q in (a, b):
        q.add_argument(
            '--workcell',
            type=Path,
            default=Path(
                os.environ.get(
                    'MILLI_ROOT',
                    str(HERE.parent / 'engine'),
                )
            ),
        )
    b = subs.add_parser('read')
    b.add_argument('episode', type=Path)
    b.set_defaults(fn=summarize)
    a = subs.add_parser('verify')
    a.add_argument(
        '--engine',
        action='store_true',
        help='check the working simulator registry without integrating physics',
    )
    a.set_defaults(fn=verify)
    args = p.parse_args()
    args.fn(args)


def verify(args):
    files = load(HERE / 'inventory.json')
    for k, v in files.items():
        require(sha(HERE / k) == v, 'release changed: ' + k)
    _, rows = catalog()
    if args.engine:
        root = Path(
            os.environ.get(
                'MILLI_ROOT',
                str(HERE.parent / 'engine'),
            )
        )
        wc = init(root, False)
        native = wc.index()
        require(rows.keys() == native.keys(), 'bad engine registry')
        for k, r in rows.items():
            t = native[k]
            require(
                all(
                    str(getattr(t, f)) == r[f]
                    for f in (
                        'key',
                        'task',
                        'arm',
                        'station',
                        'start',
                        'track',
                        'split',
                        'seed',
                        'profile',
                        'variant',
                        'exclusion',
                    )
                ),
                'inconsistent layout ' + k,
            )
        print(
            'registered',
            len(rows),
            'runnable',
            len(wc.schedule()),
            'engine',
            wc.VERSION,
            'no simulation',
        )
    print('verified', VERSION, len(files), 'files')


if __name__ == '__main__':
    main()
