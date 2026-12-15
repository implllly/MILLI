"""Read MILLI historical failures locally. Never steps simulation, loads a policy or sends controls."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
CATALOG = '4a6bcf543e113624e5182d34f1b3909f2c5afdffadf2df1c883a25610d204a70'
DIRECT = {1, 2, 3, 4, 5, 6, 9, 12, 22, 30}
PREFIX = {7, 8}
STOP = {16, 20}
HANDOFF = {5, 6, 7}
CARTESIAN = {1, 2, 3, 4, 9}


def check(valid, why):
    if not valid:
        raise ValueError(why)


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda: f.read(1024 * 1024), b''):
            h.update(b)
    return h.hexdigest()


def ah(value):
    v = np.ascontiguousarray(value)
    h = hashlib.sha256(str((v.shape, v.dtype.str)).encode())
    h.update(v.tobytes())
    return h.hexdigest()


def file_json(p):
    return json.loads(p.read_bytes())


def convert(ctrl):
    check(ctrl.ndim == 2 and ctrl.shape[1] in (8, 16), 'unexpected native action width')
    parts = []
    for block in np.hsplit(ctrl, ctrl.shape[1] // 8):
        check(np.array_equal(block[:, 6], block[:, 7]), 'independent jaw positions cannot be combined')
        v = np.c_[block[:, :6], block[:, 6] + block[:, 7]]
        check(np.array_equal(np.c_[v[:, :6], v[:, 6:] * 0.5, v[:, 6:] * 0.5], block), 'jaw round trip')
        parts.append(v)
    return np.hstack(parts)


def channels(width):
    if width == 8:
        return ['x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw', 'gap_m']
    check(width in (7, 14), 'unexpected action shape')
    return [
        side + '_' + key
        for side in (('L', 'R') if width == 14 else ('R',))
        for key in [f'q{i}_rad' for i in range(1, 7)] + ['gap_m']
    ]


def episode_arrays(path):
    with np.load(path, allow_pickle=False) as f:
        t = json.loads(str(f['report']))
        a = f['actions']
        y = f['rewards']
        chain = f['observations']
        events = json.loads(str(f['events']))
    check(ah(a) == t['action_sha256'], 'episode action hash')
    check(len(a) == t['steps'] == len(y) == len(chain) - 1, 'episode length mismatch')
    check(np.isfinite(a).all() and np.isfinite(y).all(), 'non-finite episode')
    h = hashlib.sha256(
        json.dumps(list(map(str, chain)), sort_keys=True, allow_nan=False).encode()
    ).hexdigest()
    check(t['observation_chain'] == h and len(events) == t['queries'], 'observation ledger')
    pos = 0
    for d in events:
        check(
            d['tick'] == pos
            and d['hash'] == chain[pos]
            and 0 < d['planned'] <= t['config']['protocol']['maximum_chunk'],
            'episode query',
        )
        pos += d['planned']
    check(pos == len(a), 'episode commands')
    check(t['metrics']['strict'] is False, 'non-failure episode')
    return a, t


def actions(number, root=ROOT):
    check(type(number) is int and 1 <= number <= 33, 'choose task 1 through 33')
    base = root / 'cases' / f'{number:02}'
    m = file_json(base / 'record.json')
    check(m['number'] == number and m['strict'] is False and m['failed'], 'not a negative record')
    n = number
    check(
        m['origin'] == ('episode' if n in DIRECT else 'prefix' if n in PREFIX else 'trace'),
        'wrong origin',
    )
    check(
        m['end'] == ('prefix' if n in PREFIX else 'cutoff' if n in STOP else 'complete'), 'wrong ending'
    )
    check(m['start'] == ('handoff' if n in HANDOFF else 'feed'), 'wrong start')
    check(m['arm'] == {2: 'piper', 3: 'panda'}.get(n, 'ac'), 'wrong robot')
    check(m['command'] == ('pose_base' if n in CARTESIAN else 'joint'), 'wrong command')
    check(m['hz'] == (50 if n == 1 else 200 if n in CARTESIAN else 1000), 'wrong rate')
    check(m['source']['original'] == sha(base / 'original.json'), 'source link')
    r = file_json(base / 'original.json')
    check(r['key'] == m['key'] and r['source_sha256'] == m['source']['source'], 'old evidence')
    if n in DIRECT:
        check(m['source']['episode'] == sha(base / 'episode.npz'), 'episode archive')
        a, t = episode_arrays(base / 'episode.npz')
        p = t['config']['protocol']
        check(
            t['config']['task'] == m['source_task'] and t['config']['options']['arm'] == m['arm'],
            'recorded task or robot',
        )
        check(t['config']['options'] == m['options'], 'recorded fixture differs')
        check(all(m[k] == p[k] for k in ['start', 'command', 'hz']), 'recorded protocol')
        check(
            set(m['failed']) == {k for k, v in t['metrics']['detail']['checks'].items() if not v},
            'failure does not match recorded verdict',
        )
    if n in PREFIX:
        x = r['failed_record']
        check(x['action_file_sha256'] == sha(base / 'segment.npz'), 'prefix archive')
        with np.load(base / 'segment.npz', allow_pickle=False) as z:
            a = z['actions']
        check(
            ah(a) == x['prefix_actions'] and len(a) == x['prefix_commands'] < x['original_steps'],
            'prefix extent',
        )
        check(x['failed'] == m['failed'] and x['task'] == m['task'], 'prefix grade')
    if (base / 'controls.npz').is_file():
        with np.load(base / 'controls.npz', allow_pickle=False) as z:
            c = z['ctrl']
        check(ah(c) == m['controls_sha256'], 'motor target fingerprint')
        s = file_json(base / 'summary.json')
        check(
            s['config'] == sha(base / 'config.json')
            and s['trace'] == m['source']['trace']
            and s['witness'] == m['source']['witness'],
            'native provenance',
        )
        b = convert(c)
        if n in DIRECT:
            check(np.array_equal(a, b), 'native and public action disagreement')
        a = b
    elif n not in PREFIX and n not in DIRECT:
        raise ValueError('native control file missing')
    check(a.ndim == 2 and len(a) > 0 and a.shape == (m['steps'], m['width']), 'command dimensions')
    check(m['width'] == (8 if n in CARTESIAN else 7 if n <= 8 else 14), 'command channels')
    check(ah(a) == m['action_sha256'] and np.isfinite(a).all(), 'command digest')
    check(m['columns'] == channels(m['width']), 'units')
    check(abs(m['seconds'] - m['steps'] / m['hz']) < 1e-8, 'duration')
    check(abs(m['ticks'] * m['step_us'] - m['seconds'] * 1e6) < 0.001, 'solver duration')
    cursor = 0
    for label, start, end in m['phases']:
        check(label and start == cursor and start < end <= len(a), 'invalid phase spans')
        cursor = end
    check(cursor in (0, len(a)), 'incomplete phase spans')
    check(m['reference']['strict'] == (n != 1), 'reference coverage')
    check((m['source_task'] is None) == (m['origin'] == 'trace'), 'unsupported task version')
    if m['source_task']:
        check((m['source_task'] != m['task']) == (n in {4, 12}), 'unreported task-version difference')
    check(
        (m['action_sha256'] == m['reference']['action_sha256']) == (n in (1, 22)),
        'reference action mapping',
    )
    if n == 22:
        for v, options in [
            (('nominal', 'full'), m['reference']['options']),
            (('inverse', 'screen'), m['options']),
        ]:
            check((options['variant'], options['precision']) == v, 'optical configuration')
    validate_grade(base, m)
    a.setflags(write=False)
    return a, m


def validate_grade(base, m):
    """Bind the original negative to its actual task, grade, configuration and archived motion."""
    n = m['number']
    orig = file_json(base / 'original.json')
    r = orig['failed_record']
    src = m['source']
    if n in DIRECT:
        with np.load(base / 'episode.npz', allow_pickle=False) as z:
            t = json.loads(str(z['report']))
        j = t['metrics']
        if n == 1:
            check(
                src['episode'] == r['文件摘要']
                and m['failed'] == ['control']
                and j['inserted_and_retained'],
                'RJ45 ledger',
            )
        if n in (2, 3, 4, 9):
            x = file_json(base / 'run.json')
            check(x['episode'] == t and x['sha256'] == src['episode'], 'episode producer')
            check(
                r['strict'] == 'False' and r['arm'] == m['arm'] and int(r['seed']) == t['seed'], 'trial'
            )
            check(x['build'] == m['source_build'], 'version')
            if n == 9:
                check(
                    src['episode'] == r['archive_sha256'] and m['action_sha256'] == r['action_digest'],
                    'header command evidence',
                )
                check(
                    r['layout'] == t['config']['options']['layout'] and r['reject'] == 'load',
                    'header fixture',
                )
            else:
                check(
                    src['episode'] == r['archive_hash'] and m['action_sha256'] == r['action_hash'],
                    'action evidence',
                )
                check(
                    j['integrator_trace'] == r['trace_hash'] and m['source_task'] == r['task'],
                    'physics link',
                )
            check(src['diagnostic'] == x.get('trace_sha256', x.get('diagnostic_sha')), 'diagnostic')
        if n in (5, 6, 12, 22, 30):
            check(j['integrator_trace'] == src['observer'], 'episode sensor link')
    if not (base / 'controls.npz').exists():
        return
    c = file_json(base / 'config.json')
    s = file_json(base / 'summary.json')
    with np.load(base / 'controls.npz', allow_pickle=False) as f:
        ctrl = f['ctrl']
    h = hashlib.sha256(np.ascontiguousarray(ctrl).data).hexdigest()
    check(s.get('ticks', s.get('balance', {}).get('ticks')) == m['ticks'], 'clock mismatch')
    check(s.get('steps', len(ctrl)) == len(ctrl), 'number of native commands')
    check((s.get('fault') or '') == m['fault'], 'fault evidence')
    if 'planned' in c:
        check((len(ctrl) < c['planned'] if n in STOP else len(ctrl) == c['planned']), 'execution extent')
    if n >= 10:
        design = c['trial']['design'] if 'trial' in c else c['design']
        check(float(design['step']) == m['step_us'], 'integration time step')
    check(s.get('order', s.get('control', h)) == h, 'target bytes')
    if n == 20:
        check(h == r['executed_sha256'] and s['raw'] == r['observer_sha256'], 'seal motion')
        check(s['fault'] == r['cutoff'] == 'pressure' and r['passed'] == 'False', 'pressure limit')
        check(
            c['tape'] == r['planned_actions_sha256'] and c['q0'] == r['q_initial_sha256'],
            'seal identity',
        )
        check(r['missing'].split('|') == m['failed'], 'seal failed criteria')
        return
    g = file_json(base / 'grade.json')
    if n in (5, 6):
        check(g['source'] == s['config'] and g['physics'] == s['raw'] and g['grade'] == r, 'M3 case')
        check(g['mode'] == m['mode'] and g['key'] == m['key'], 'M3 task')
        v = r
    elif n in (10, 11):
        check(g == s and all(g[k] == x for k, x in r.items()), 'fixture detail')
        check(c['id'] == m['key'], 'fixture identifier')
        v = g
    elif n in (12, 13, 14, 15, 16, 17):
        if n == 17:
            check(
                not c['design']['lips'] and g == r['record'] and g['mode'] == 'install',
                'off-roster retaining lip',
            )
            check(r['source_digest'] == s['raw'], 'clip sensor proof')
        else:
            check(r['id'] == m['key'] and r['strict'] == 'False', 'historical trial')
            check(all(r[k] == s[k] for k in ('trace', 'config', 'witness')), 'CSV hashes')
            check(r['failed'].split('|') == g['failed'], 'reported constraints')
        check(
            all(g[k] == s[k] for k in ('trace', 'config', 'witness')) and g['control'] == h,
            'fixture hashes',
        )
        check(g['strict'] is False and g.get('fault', '') == m['fault'], 'strict or cutoff')
        v = g
    elif n in (18, 19):
        check(
            r['summary'] == sha(base / 'summary.json') and r['control'] == h == g['control'],
            'seal trial',
        )
        check(g['trace'] == s['trace'] and g['raw'] == s['raw'] == r['witness'], 'seal sensors')
        check(g['mode'] == r['purpose'] == m['mode'] and r['passed'] == 'False', 'seal goal')
        v = g
    elif n in (21, 22):
        check(
            g['summary'] == r['record'] == sha(base / 'summary.json') and r['control'] == h, 'optics run'
        )
        check(
            g['key'] == r['key'] and g['mode'] == r['task'] == m['mode'] and g['strict'] is False,
            'optics goal',
        )
        check(s['raw'] == r['observer'] and r['config'] == s['config'], 'optics observer')
        v = g['detail']
    else:
        check(g['summary'] == sha(base / 'summary.json'), 'multi-goal grade')
        if n in (26, 27, 28):
            revised = file_json(base / 'revision.json')
            check(
                revised['archive'] == sha(base / 'grade.json') and r[m['mode']] == 'False',
                'slide revision',
            )
            check(revised['key'] == g['key'] == r['key'] == c['key'], 'slide case')
            entry = revised['tasks'][m['mode']]
        elif n == 29:
            check(g['v2']['guided']['strict'] is False and r['revised'] == 'False', 'slide regrade')
            check(
                r['ordered'] == h and r['witness'] == s['raw'] and r['model'] == c['model'], 'slide run'
            )
            entry = g['v2']['guided']
        else:
            entry = g['tasks'][m['mode']]
            check(entry == r and g['key'] == m['key'], 'multi-goal link')
        check(entry['strict'] is False, 'wrong subtask result')
        v = entry['detail']
    check(v.get('passed', False) is False and v['failed'] == m['failed'], 'failed native criteria')
    check({k for k, a in v['checks'].items() if not a} == set(m['failed']), 'native check mismatch')
    if n in DIRECT:
        check(j['detail']['checks'] == v['checks'], 'framing changed the recorded verdict')


def table_record(m):
    arms = {'ac': 'AC-One', 'piper': 'PiPER', 'panda': 'Panda'}
    kinds = {'episode': '历史回合', 'trace': '执行器记录', 'prefix': '原轨迹截段'}
    ends = {'complete': '执行到末尾', 'cutoff': '触发中止', 'prefix': '截段重判'}
    return {
        '编号': f'{m["number"]:02}',
        '工位': m['station'],
        '任务': m['target'],
        '反例说明': m['note'],
        '本体': arms[m['arm']],
        '起点': '中途交接' if m['start'] == 'handoff' else '料位',
        '反例记录': m['key'],
        '指令来源': kinds[m['origin']],
        '结束方式': ends[m['end']],
        '中止原因': m['fault'] or '',
        '频率_Hz': str(m['hz']),
        '指令数': str(m['steps']),
        '时长_s': str(m['seconds']),
        '指令类型': m['command'],
        '列数': str(m['width']),
        '任务判定项': '|'.join(m['failed']),
        '适用范围': m['warning'],
        '目录任务ID': m['task'],
        '原始任务ID': m['source_task'] or '',
        '动作SHA256': m['action_sha256'],
        '证据文件': f'cases/{m["number"]:02}/record.json',
    }


def reference(n, folder, root=ROOT):
    """Read an existing AC-One reference; do not label it as a matched experimental pair."""
    _, m = actions(n, root)
    base = Path(folder) / 'examples'
    check(sha(base / 'MILLI-v1.0-examples.csv') == CATALOG, 'expected MILLI-Grus 1.0 examples')
    b = base / f'episodes/{n:02}-ac.npz'
    check(sha(b) == m['reference']['file_sha256'], 'reference fingerprint')
    with np.load(b, allow_pickle=False) as f:
        a = f['actions']
        r = json.loads(str(f['report']))
    check(ah(a) == r['action_sha256'] == m['reference']['action_sha256'], 'reference array')
    check(r['config']['task'] == m['task'] and r['metrics']['strict'] is (n != 1), 'reference grade')
    check(r['config']['protocol']['start'] == m['reference']['start'], 'reference start')
    check(
        r['config']['options']['arm'] == 'ac' and len(a) == m['reference']['steps'], 'reference channels'
    )
    return a, r


def pair_info(n, folder, root=ROOT):
    a, m = actions(n, root)
    b, r = reference(n, folder, root)
    p = r['config']['protocol']
    fields = ('arm', 'start', 'command', 'hz', 'width', 'steps', 'task')
    initial = ['ac', p['start'], p['command'], p['hz'], b.shape[1], len(b), r['config']['task']]
    print('列名                 目录参考记录                    历史反例')
    for k, x in zip(fields, initial):
        y = (m['source_task'] or '开发记录，未声明原任务版本') if k == 'task' else m[k]
        print(f'{k:<20} {str(x):<31} {y}')
    for k in ['layout', 'precision', 'variant']:
        x = r['config']['options'].get(k, '-')
        y = m.get('options', {}).get(k, '-')
        print(f'{k:<20} {str(x):<31} {y}')
    print('参考判定', '通过' if r['metrics']['strict'] else '失败')
    print('反例判定', m['note'], m['warning'])
    print('公共动作数组是否完全相同', np.array_equal(a, b))
    print('历史参考与反例仅用于检查任务判据。不同起点、配置或版本的记录不能视为同条件对照。')


def verify(root=ROOT):
    hashes = file_json(root / 'sha256.json')
    names = {str(f.relative_to(root).as_posix()) for f in (root / 'cases').rglob('*') if f.is_file()}
    check(names == {k for k in hashes if k.startswith('cases/')}, 'unexpected or missing case files')
    for rel, h in hashes.items():
        p = root / rel
        check(p.resolve().is_relative_to(root.resolve()) and not p.is_symlink() and sha(p) == h, rel)
    data = [actions(n, root)[1] for n in range(1, 34)]
    with (root / 'MILLI-v1.0-Failures.csv').open(encoding='utf-8-sig') as f:
        check(list(csv.DictReader(f)) == [table_record(row) for row in data], 'table mismatch')
    check(len({v['task'] for v in data}) == 33, 'duplicate objectives')
    check(
        data[30]['action_sha256'] == data[31]['action_sha256']
        and data[30]['failed'] != data[31]['failed'],
        'shared bridge path',
    )
    check(data[26]['mode'] == 'extract' and data[27]['mode'] == 'seat', 'slide mode assignment')
    check(
        {v['number'] for v in data if v['source']['source_type'] == 'observer_bytes'} == {7, 8, 17},
        'raw observer hashes',
    )
    return data


def export(number, dst, root=ROOT):
    a, m = actions(number, root)
    with dst.open('x', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f)
        w.writerow(['index', 'time_from_start_s'] + m['columns'])
        for tick, row in enumerate(a):
            w.writerow([tick, tick / m['hz'], *row])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='op', required=True)
    sub.add_parser('verify')
    sub.add_parser('list')
    q = sub.add_parser('show')
    q.add_argument('number', type=int)
    q = sub.add_parser('compare')
    q.add_argument('number', type=int)
    q.add_argument('grus', type=Path)
    q = sub.add_parser('export')
    q.add_argument('number', type=int)
    q.add_argument('destination', type=Path)
    args = p.parse_args()
    if args.op == 'verify':
        data = verify()
        print(
            'Verified',
            len(data),
            'task records and',
            len({v['action_sha256'] for v in data}),
            'distinct command arrays. No physics rerun.',
        )
    elif args.op == 'list':
        for n in range(1, 34):
            m = file_json(ROOT / 'cases' / f'{n:02}' / 'record.json')
            print(
                f'{n:02} {m["station"]} / {m["target"]} | {m["arm"]} {m["hz"]} Hz | {m["origin"]} {m["end"]} | {m["note"]}'
            )
    elif args.op == 'show':
        a, m = actions(args.number)
        print(json.dumps({k: v for k, v in m.items() if k != 'phases'}, indent=2, ensure_ascii=False))
        print('Phase segments:', len(m['phases']))
    elif args.op == 'compare':
        pair_info(args.number, args.grus)
    else:
        export(args.number, args.destination)


if __name__ == '__main__':
    main()
