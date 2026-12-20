"""MILLI portable scorecard. Reads files only and never imports the simulation engine."""

import argparse
import json
from pathlib import Path
import sys
from zipfile import BadZipFile

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from milli_eval.dimensions import ROBOTS
from milli_eval.protocol_v2 import listing
from scorecard import unified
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
    if a.suite == "unified":
        return unified.save_plan(a, options)
    require(not any(v is not None for v in (a.seed, a.episodes, a.domain)),
            "--seed, --episodes and --domain apply to the unified suite")
    require(a.arm is None or a.arm in ARMS, "unsupported industrial robot")
    if a.task:
        require(len(a.task) == 1, "use one task for registered plans")
        filters["task"] = int(a.task[0])
    item = save_plan(a.output, filters, options)
    return {k: item[k] for k in ('coverage', 'protocol', 'plan_sha256')}


def verify_plan(a):
    if unified.matches(a.plan):
        return unified.describe(unified.open_plan(a.plan))
    return {k: v for k, v in open_plan(a.plan)[0].items() if k != "keys"}


def generate(a):
    if unified.matches(a.plan):
        return unified.report(a)
    data, rows = open_plan(a.plan)
    checks = dict(receipts=a.require_receipts, release=data['release_sha256'],
                  visual_profile=data.get('visual_profile'))
    first = collect(a.runs, rows, data['protocol'], **checks)
    second = collect(a.compare, rows, data['protocol'], **checks) if a.compare is not None else None
    card = report(data, rows, first, second)
    card.update({k: data[k] for k in ('robot_sha256', 'visual_profile') if k in data})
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
    menu.add_argument('--unified', action='store_true', help='list all 63 tasks and their capability checks')
    menu.set_defaults(
        fn=lambda a: listing() if a.unified else dict(
            unified={k: v for k, v in listing().items() if k != "entries"},
            eligible=stats([v for v in registry().values() if not v['exclusion']]),
            excluded=sum(bool(v['exclusion']) for v in registry().values()),
        )
    )
    c = cmds.add_parser('plan', help='write a predeclared plan and its ordered case list')
    c.add_argument('suite', choices=['unified', *SUITES])
    c.add_argument('output', type=Path)
    c.add_argument('--task', action='append', metavar='ID', help='industrial number or unified task slug (repeatable)')
    c.add_argument('--arm', choices=ROBOTS)
    c.add_argument('--domain', choices=('industrial', 'everyday'), help='filter unified tasks')
    c.add_argument('--episodes', type=int, help='seeds per unified task (default 1)')
    c.add_argument('--seed', type=int, help='first unified seed (default 0)')
    c.add_argument('--hand', choices=('auto', 'left', 'right'))
    c.add_argument('--views', choices=('mounted', 'active'))
    c.add_argument('--capability', choices=TAGS)
    c.add_argument('--profile')
    c.add_argument('--observation', choices=MODES)
    c.add_argument('--action', dest='command', choices=ACTIONS)
    c.add_argument('--hz', type=int, choices=FREQ)
    c.add_argument('--chunk', type=int, dest='maximum_chunk')
    for x in ('width', 'stride', 'samples'):
        c.add_argument('--' + x, type=int)
    c.add_argument('--language', choices=['zh', 'en'])
    c.set_defaults(fn=plan_cmd, **DEFAULTS)
    v = cmds.add_parser('verify', help='reconstruct a plan from the release registry')
    v.add_argument('plan', type=Path)
    v.set_defaults(fn=verify_plan)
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
    from scorecard.rescore import compare
    rescore = cmds.add_parser("rescore", help="compare native/v1 and current rules from a bundle or raw archive")
    rescore.add_argument("source", type=Path)
    rescore.add_argument("output", type=Path)
    rescore.set_defaults(fn=lambda a: compare(a.source, a.output))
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
