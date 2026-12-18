"""Fixed MILLI evaluation manifests. This module has no simulator dependency."""

from collections import Counter
import csv
import io
import hashlib
import json
from pathlib import Path
from functools import lru_cache

from engine.milli_robots import robot_digest
from engine.milli_robots.protocol import (
    COMMANDS as ACTIONS, CONTROL_HZ as FREQ, OBSERVATIONS as MODES, INTERFACE_VERSION,
)
from runner import milli

ROOT = Path(__file__).resolve().parent
BUILD = milli.BUILD
RELEASE = milli.sha(milli.HERE / 'inventory.json')
REGISTRY = '81373feb180d19017fb673d4d1136b2a96c87a9dbe638d1ac66f980b68189a99'
VERSION = 'milli-scorecard-2.0'
RUNNER = milli.CORE_VERSION
SUITES = 'dev val test stress matched specific tolerance fault base all'.split()
ARMS = ['ac', 'piper', 'l5', 'panda']
TAGS = 'mounting insertion locking loosening inspection'.split()
CASE_FIELDS = 'key task number base_group workcell_zh task_zh arm split profile variant start'.split()
GROUP = 'track number task arm split start profile variant'.split()
DEFAULTS = dict(
    observation='rgb_proprio',
    command='joint',
    hand='auto',
    views='mounted',
    hz=20,
    language='zh',
    maximum_chunk=12,
    width=320,
    samples=4,
    stride=1,
    render_threads=1,
    revision=INTERFACE_VERSION,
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
        p['revision'] == DEFAULTS['revision'] and p['language'] in ('en', 'zh'),
        'revision or language',
    )
    require(p['observation'] in MODES and p['command'] in ACTIONS, 'action or observation')
    require(p['hand'] in ('auto', 'left', 'right'), 'hand')
    require(p['views'] in ('mounted', 'active'), 'views')
    if p['hand'] != 'auto':
        missing = [r['key'] for r in rows if p['hand'] not in r['available_hands'].split()]
        require(not missing, f"requested {p['hand']} hand unavailable on {missing}. "
                "The plan cannot silently change hands or omit cases.")
    require(p['hz'] in FREQ and 1 <= p['maximum_chunk'] <= 64, 'clock or chunk')
    require(
        p['width'] % 16 == 0
        and 96 <= p['width'] <= 2048
        and 1 <= p['samples'] <= 512
        and p['render_threads'] == 1,
        'render settings',
    )
    require(1 <= p['stride'] <= min(r['seconds'] * p['hz'] for r in rows), 'image stride')


def run_options(p, r):
    return {**{k: v for k, v in p.items() if k not in ('revision', 'hand', 'views')}, 'horizon': r['seconds'] * p['hz']}


def routing(p, r):
    selected = r['control_hand'] if p['hand'] == 'auto' else p['hand']
    return dict(hand=p['hand'], control_hand=selected, views=p['views'])


def sensors(p, r):
    if not p['observation'].startswith('rgb'):
        return []
    hand = routing(p, r)['control_hand']
    if p['views'] == 'active' and hand in ('left', 'right'):
        return ['head', hand + '_wrist']
    return r['cameras'].split(' + ')


def plan(selection, protocol, visual_profile=None):
    rows = select(**selection)
    validate_protocol(protocol, rows)
    data = dict(
        format=VERSION,
        runner=RUNNER,
        release_sha256=RELEASE,
        registry_sha256=REGISTRY,
        robot_sha256={key: robot_digest(key) for key in sorted({r['arm'] for r in rows})},
        selection=selection,
        protocol=protocol,
        budget='full-budget',
        coverage=stats(rows),
        keys=[r['key'] for r in rows],
    )
    if protocol['observation'].startswith('rgb'):
        if visual_profile is None:
            from engine.visual_profile import stamp
            visual_profile = stamp() or 'legacy'
        require(isinstance(visual_profile, str) and visual_profile, 'invalid visual profile')
        data['visual_profile'] = visual_profile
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
    fresh, rows = plan(doc['selection'], doc['protocol'], doc.get('visual_profile'))
    require(canonical(doc) == canonical(fresh), 'plan changed or incomplete')
    folder = src if src.is_dir() else src.parent
    require(checksum(folder / 'cases.csv') == fresh['cases_sha256'], 'cases.csv differs from plan')
    return fresh, rows
