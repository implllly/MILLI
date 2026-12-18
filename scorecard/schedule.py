"""MILLI v1.3 fixed manifests. This module has no simulator dependency."""

from collections import Counter
import csv
import io
import hashlib
import json
from pathlib import Path
from functools import lru_cache

ROOT = Path(__file__).resolve().parent
BUILD = '66a3bdee43a6bea00d2e7b9bb9d897c8b6d6614ac0a0ea6286c504ef55efbc57'
RELEASE = '4860175d8b539bbc6fab8a052a29da4cdbbaacb59ce465517d1a0b08be339afa'
PRE_REGISTRY_RELEASE = '30620c109f709521e6700514692ddc3902dd909e9c2296e753c74258d0c6d6d0'
PRE_DEMAND_RELEASE = 'd5311dd646dd1da90ea9b4febe36ef3e9e527f7d1b33329661aaa9c789f2c41e'
PRE_RENDER_THREADS_RELEASE = 'a5370aa2d9cd9f3a9ff55ae7a66f87875d1355e0dddccc0dff06a888073d777a'
PRE_EXPORT_RELEASE = '23eaaf3bf6fe9c387612058a482d6d129094ce5d8158cd85c19d3ae0be58be76'
REGISTRY = 'cf2f0cbdad94b57a898476c2ce0f6b87646dcab8663997a40716b15eea2e76d5'
VERSION = 'milli-scorecard-1.3'
RUNNER = 'milli-1.3.0'
SUITES = 'dev val test stress matched specific tolerance fault base all'.split()
ARMS = ['ac', 'piper', 'l5', 'panda']
TAGS = 'mounting insertion locking loosening inspection'.split()
FREQ = (5, 10, 20, 25, 40, 50, 100, 200, 400, 500, 800, 1000)
MODES = ['rgb', 'rgb_proprio', 'proprio', 'state']
ACTIONS = ['joint', 'pose_base', 'delta_base', 'delta_tool']
CASE_FIELDS = 'key task number base_group workcell_zh task_zh arm split profile variant start'.split()
GROUP = 'track number task arm split start profile variant'.split()
DEFAULTS = dict(
    observation='rgb_proprio',
    command='joint',
    hand='auto',
    hz=20,
    language='zh',
    maximum_chunk=12,
    width=320,
    samples=4,
    stride=1,
    render_threads=1,
    revision='instruction-1',
)


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def checksum(path):
    h = hashlib.sha256()
    with path.open('rb') as fp:
        for b in iter(lambda: fp.read(1024 * 1024), b''):
            h.update(b)
    return h.hexdigest()


def canonical(obj):
    return json.dumps(obj, allow_nan=False, ensure_ascii=False, sort_keys=True, separators=(',', ':'))


def unique(pairs):
    d = dict(pairs)
    require(len(d) == len(pairs), 'duplicate JSON key')
    return d


def parse(s):
    v = json.loads(s, object_pairs_hook=unique)
    canonical(v)
    return v


def load(path):
    return parse(path.read_text(encoding='utf-8-sig'))


def write(path, obj):
    with path.open('x', encoding='utf-8') as f:
        json.dump(obj, f, indent=2, allow_nan=False, ensure_ascii=False)
        f.write('\n')


def safe(v):
    # Leave numerical columns numeric. Escape spreadsheet formulas in free strings.
    if isinstance(v, str) and v.lstrip()[:1] in ('@', '+', '-', '='):
        return "'" + v
    return v


def csv_bytes(rows):
    with io.StringIO(newline='') as fp:
        header = list(dict.fromkeys(k for r in rows for k in r))
        w = csv.DictWriter(fp, fieldnames=header, lineterminator='\n')
        w.writeheader()
        w.writerows({k: safe(v) for k, v in r.items()} for r in rows)
        return fp.getvalue().encode('utf-8-sig')


def table(path, rows):
    if rows:
        with path.open('xb') as fp:
            fp.write(csv_bytes(rows))


@lru_cache(maxsize=1)
def registry():
    f = ROOT / 'registry.csv'
    require(checksum(f) == REGISTRY, 'wrong registry or line endings')
    with f.open('r', encoding='utf-8-sig', newline='') as fp:
        rows = {r['key']: r for r in csv.DictReader(fp)}
    for r in rows.values():
        for k in ('number', 'station', 'seed', 'seconds'):
            r[k] = int(r[k])
    return rows


def group(row):
    return tuple(row[k] for k in GROUP)


def physical(r):
    if r['track'] == 'base':
        return r['base_group']
    return '/'.join([r['track'], str(r['station']), r['profile'], str(r['seed'])])


def stats(rows):
    return dict(
        configurations=len(rows),
        tasks=len({r['number'] for r in rows}),
        robot_tasks=len({(r['number'], r['arm']) for r in rows}),
        arms=sorted({r['arm'] for r in rows}),
        base_starts=len({r['base_group'] for r in rows if r['track'] == 'base'}),
        stress_starts=len({r['base_group'] for r in rows if r['split'] == 'stress'}),
        matched_layouts=len({physical(r) for r in rows if r['split'] == 'matched'}),
        by_split=dict(Counter(r['split'] for r in rows)),
        full_budget_sim_seconds=sum(r['seconds'] for r in rows),
    )


def select(suite, task=None, arm=None, profile=None, capability=None):
    require(suite in SUITES, 'unknown suite')
    index = registry()

    def use(v):
        return (
            not v['exclusion']
            and (suite == 'all' or (suite == 'base' and v['track'] == 'base') or suite == v['split'])
            and (task is None or v['number'] == task)
            and (arm is None or v['arm'] == arm)
            and (profile is None or v['profile'] == profile)
            and (capability is None or capability in v['tags'].split())
        )

    keys = {k for k, r in index.items() if use(r)}
    require(keys, 'empty selection')
    # Changes of profile (e.g., seal offsets) must never drop the nominal partner.
    keys.update([index[k]['paired'] for k in keys if index[k]['paired']])
    return [r for k, r in index.items() if k in keys]


def validate_protocol(p, rows):
    require(set(p) == set(DEFAULTS), 'protocol fields')
    for k, d in DEFAULTS.items():
        require(type(p[k]) is type(d), 'invalid type ' + k)
    require(
        p['revision'] in ('instruction-1', 'original') and p['language'] in ('en', 'zh'),
        'revision or language',
    )
    require(p['observation'] in MODES and p['command'] in ACTIONS, 'action or observation')
    require(p['hand'] in ('auto', 'left', 'right'), 'hand')
    if p['hand'] != 'auto':
        missing = [r['key'] for r in rows if p['hand'] not in r['available_hands'].split()]
        require(not missing, f"requested {p['hand']} hand unavailable on {missing}. "
                "The plan cannot silently change hands or omit cases.")
    require(p['hz'] in FREQ and 1 <= p['maximum_chunk'] <= 64, 'clock or chunk')
    require(
        p['width'] % 16 == 0
        and 64 <= p['width'] <= 2048
        and p['samples'] >= 1
        and p['render_threads'] == 1,
        'render settings',
    )
    require(1 <= p['stride'] <= min(r['seconds'] * p['hz'] for r in rows), 'image stride')
    require(p['hz'] <= 50 or not any(r['number'] == 1 for r in rows), 'RJ45 supports at most 50 Hz')

    require(
        p['hz'] <= 200
        or not any(r['track'] == 'icsp' or (r['track'] == 'usb' and r['arm'] != 'ac') for r in rows),
        'extension controller limited to 200 Hz',
    )


def run_options(p, r):
    return {**{k: v for k, v in p.items() if k not in ('revision', 'hand')}, 'horizon': r['seconds'] * p['hz']}


def routing(p, r):
    selected = r['control_hand'] if p['hand'] == 'auto' else p['hand']
    return dict(hand=p['hand'], control_hand=selected)


def sensors(p, r):
    return r['cameras'].split(' + ') if p['observation'].startswith('rgb') else []


def plan(selection, protocol):
    rows = select(**selection)
    validate_protocol(protocol, rows)
    data = dict(
        format=VERSION,
        runner=RUNNER,
        release_sha256=RELEASE,
        registry_sha256=REGISTRY,
        selection=selection,
        protocol=protocol,
        budget='full-budget',
        coverage=stats(rows),
        keys=[r['key'] for r in rows],
    )
    data['cases_sha256'] = sha(csv_bytes(external_rows(rows, protocol)))
    data['plan_sha256'] = sha(canonical(data).encode())
    return data, rows


def external_rows(rows, protocol):
    return [
        dict(
            {
                k: r[k]
                for k in 'key number workcell_zh task_zh tags track split arm start profile variant seed paired base_group seconds'.split()
            },
            layout_group=physical(r),
            **routing(protocol, r),
            horizon=run_options(protocol, r)['horizon'],
            sensors=' + '.join(sensors(protocol, r)),
        )
        for r in rows
    ]


def save_plan(out, selection, protocol):
    data, rows = plan(selection, protocol)
    out.mkdir(parents=True, exist_ok=False)
    write(out / 'plan.json', data)
    table(out / 'cases.csv', external_rows(rows, protocol))
    return data


def open_plan(src):
    doc = load(src / 'plan.json' if src.is_dir() else src)
    fresh, rows = plan(doc['selection'], doc['protocol'])
    if doc.get('release_sha256') in (PRE_REGISTRY_RELEASE, PRE_EXPORT_RELEASE, PRE_RENDER_THREADS_RELEASE, PRE_DEMAND_RELEASE):
        # Preserve old registrations without mixing submissions across runner releases.
        fresh['release_sha256'] = doc['release_sha256']
        del fresh['plan_sha256']
        fresh['plan_sha256'] = sha(canonical(fresh).encode())
    require(canonical(doc) == canonical(fresh), 'plan changed or incomplete')
    folder = src if src.is_dir() else src.parent
    require(checksum(folder / 'cases.csv') == fresh['cases_sha256'], 'cases.csv differs from plan')
    return fresh, rows
