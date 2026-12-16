"""MILLI v1.3 portable scorecard. Reads files only and never imports the simulation engine."""

import argparse
import json
from pathlib import Path
import sys
from zipfile import BadZipFile
from schedule import (
    SUITES,
    ARMS,
    TAGS,
    MODES,
    ACTIONS,
    FREQ,
    DEFAULTS,
    ROOT,
    canonical,
    open_plan,
    save_plan,
    registry,
    stats,
    checksum,
    require,
    table,
    write,
)
from tracecheck import collect, inspect
from summary import report


def plan_cmd(a):
    filters = {f: getattr(a, f) for f in ['suite', 'task', 'arm', 'profile', 'capability']}
    options = {k: getattr(a, k, v) for k, v in DEFAULTS.items()}
    item = save_plan(a.output, filters, options)
    return {k: item[k] for k in ('coverage', 'protocol', 'plan_sha256')}


def generate(a):
    data, rows = open_plan(a.plan)
    first = collect(a.runs, rows, data['protocol'], a.require_receipts, data['release_sha256'])
    second = (
        collect(a.compare, rows, data['protocol'], a.require_receipts, data['release_sha256']) if a.compare is not None else None
    )
    card = report(data, rows, first, second)
    if a.require_complete:
        require(
            all(m['coverage']['complete'] for m in card['methods'].values()), 'incomplete submission'
        )
    out = a.output
    out.mkdir(parents=True, exist_ok=False)
    write(out / 'report.json', card)
    for name, m in card['methods'].items():
        groups = [dict(r, failed_checks=canonical(r['failed_checks'])) for r in m['groups']]
        table(out / (name + '-scores.csv'), groups)
        table(out / (name + '-cases.csv'), m['outcomes'])
        table(out / (name + '-variants.csv'), m['paired'])
    if second is not None:
        table(out / 'A-vs-B.csv', card['comparison'])
    return dict(
        plan_sha256=card['plan_sha256'],
        evidence=card['evidence'],
        coverage={k: v['coverage'] for k, v in card['methods'].items()},
    )


def demo():
    from examples import RECORDS

    rows = []
    for rel, digest, key, steps, last, ok in RECORDS:
        path = ROOT / 'examples' / rel
        require(checksum(path) == digest, 'unexpected demonstration archive ' + rel)
        v = inspect(path)
        require(
            (v['task'], v['steps'], v['terminal_reward'], v['strict']) == (key, steps, last, ok),
            'record changed ' + rel,
        )
        rows.append(dict(file=rel, steps=steps, last_reward=last, strict=ok, failed=v['failed']))
    return dict(
        scope='original reference and diagnostic files only',
        physics_replayed=False,
        scored_methods=0,
        records=rows,
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    cmds = p.add_subparsers(required=True)
    menu = cmds.add_parser('catalog', help='show eligibility counts')
    menu.set_defaults(
        fn=lambda a: dict(
            eligible=stats([v for v in registry().values() if not v['exclusion']]),
            excluded=sum(bool(v['exclusion']) for v in registry().values()),
        )
    )
    c = cmds.add_parser('plan', help='write a predeclared plan and its ordered case list')
    c.add_argument('suite', choices=SUITES)
    c.add_argument('output', type=Path)
    c.add_argument('--task', type=int, metavar='NUMBER')
    c.add_argument('--arm', choices=ARMS)
    c.add_argument('--hand', choices=('auto', 'left', 'right'))
    c.add_argument('--capability', choices=TAGS)
    c.add_argument('--profile')
    c.add_argument('--observation', choices=MODES)
    c.add_argument('--action', dest='command', choices=ACTIONS)
    c.add_argument('--hz', type=int, choices=FREQ)
    c.add_argument('--chunk', type=int, dest='maximum_chunk')
    for x in ('width', 'stride', 'samples'):
        c.add_argument('--' + x, type=int)
    c.add_argument('--language', choices=['zh', 'en'])
    c.add_argument('--original', dest='revision', action='store_const', const='original')
    c.set_defaults(fn=plan_cmd, **DEFAULTS)
    v = cmds.add_parser('verify', help='reconstruct a plan from the release registry')
    v.add_argument('plan', type=Path)
    v.set_defaults(fn=lambda a: {k: v for k, v in open_plan(a.plan)[0].items() if k != 'keys'})
    i = cmds.add_parser('inspect', help='examine a single archived episode, no method credit')
    i.add_argument('episode', type=Path)
    i.set_defaults(fn=lambda a: inspect(a.episode))
    d = cmds.add_parser('demo', help='read three real reference files without running a policy')
    d.set_defaults(fn=lambda a: demo())
    s = cmds.add_parser(
        'report', help='validate full-budget directories against the plan and write summaries'
    )
    s.add_argument('plan', type=Path)
    s.add_argument('runs', type=Path, help='one direct subdirectory per MILLI run')
    s.add_argument('output', type=Path)
    s.add_argument('--compare', type=Path, help='second run root under the same plan')
    s.add_argument(
        '--require-receipts',
        action='store_true',
        help='require matching locally supplied audit.json on every submitted run',
    )
    s.add_argument(
        '--require-complete',
        action='store_true',
        help='fail instead of reporting bounds on missing cases',
    )
    s.set_defaults(fn=generate)
    a = p.parse_args()
    try:
        print(json.dumps(a.fn(a), indent=2, allow_nan=False, ensure_ascii=False))
    except (
        ValueError,
        TypeError,
        KeyError,
        AttributeError,
        IndexError,
        OSError,
        EOFError,
        ImportError,
        BadZipFile,
    ) as e:
        p.error(str(e))


if __name__ == '__main__':
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(encoding='utf-8')
    main()
