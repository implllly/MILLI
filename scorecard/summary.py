"""Disjoint scorecards and paired counts. No simulator or ML packages required."""

from collections import Counter, defaultdict
from schedule import GROUP, require, group, physical


def buckets(rows):
    g = defaultdict(list)
    for r in rows:
        g[group(r)].append(r)
    return [g[k] for k in sorted(g)]


def header(items):
    r = items[0]
    return dict(
        **{k: r[k] for k in GROUP},
        workcell_zh=r['workcell_zh'],
        task_zh=r['task_zh'],
        tags=r['tags'],
        fixtures=len({physical(q) for q in items}),
        planned=len(items),
    )


def coverage(rows, seen):
    require(set(seen) <= {r['key'] for r in rows}, 'foreign key')
    evidence = next(iter(seen.values()), None)
    return dict(
        method=evidence['method'] if evidence else None,
        label=evidence['label'] if evidence else None,
        planned=len(rows),
        submitted=len(seen),
        missing=len(rows) - len(seen),
        complete=len(rows) == len(seen),
        supplied_receipts=sum(int(q['receipt']) for q in seen.values()),
    )


def outcomes(rows, seen):
    guide = []
    for r in rows:
        k = r['key']
        v = seen.get(k)
        status = 'missing'
        if v is not None:
            if r['split'] == 'fault':
                status = 'invalid_part_accepted' if v['strict'] else 'invalid_part_rejected'
            else:
                status = 'pass' if v['strict'] else 'fail'
        guide.append(
            dict(
                key=k,
                number=r['number'],
                arm=r['arm'],
                split=r['split'],
                profile=r['profile'],
                variant=r['variant'],
                start=r['start'],
                fixture=physical(r),
                paired=r['paired'],
                status=status,
                strict=v['strict'] if v else None,
                terminal_reward=v['terminal_reward'] if v else None,
                steps=v['steps'] if v else None,
                failed=' | '.join(v['failed']) if v else '',
                fault=v['fault'] if v else '',
                archive_sha256=v['archive'] if v else '',
                receipt=v['receipt'] if v else None,
            )
        )
    return guide


def aggregate(rows, seen):
    out = []
    for items in buckets(rows):
        span = header(items)
        present = [seen[r['key']] for r in items if r['key'] in seen]
        n, k = len(items), len(present)
        passed = sum(int(x['strict']) for x in present)
        if span['split'] == 'fault':
            # Failing to install a bent pin does not mean the method detected the defect.
            grades = dict(invalid_accepted=passed, invalid_rejected=k - passed)
        else:
            grades = dict(
                passed=passed,
                failed=k - passed,
                rate=passed / n if k == n else None,
                lower=passed / n,
                upper=(passed + n - k) / n,
            )
        keys = Counter(t for v in present for t in v['failed'])
        out.append(
            dict(
                **span,
                submitted=k,
                missing=n - k,
                **grades,
                faults=sum(bool(v['fault']) for v in present),
                failed_checks=dict(keys),
            )
        )
    return out


def transitions(pairs):
    # None denotes unobserved. A rejection is a measured outcome.
    c = Counter((int(a), int(b)) for a, b in pairs if a is not None and b is not None)
    n = len(pairs)
    finished = sum(c.values())
    return dict(
        complete_pairs=finished,
        missing_pairs=n - finished,
        n00=c[0, 0],
        n01=c[0, 1],
        n10=c[1, 0],
        n11=c[1, 1],
        delta_first_minus_second=(c[1, 0] - c[0, 1]) / n if n and finished == n else None,
    )


def bit(seen, k):
    return seen[k]['strict'] if k in seen else None


def by_variant(rows, seen):
    opts = [r for r in rows if r['paired'] and r['split'] in ('stress', 'tolerance')]
    out = []
    for items in buckets(opts):
        pairs = [(bit(seen, q['paired']), bit(seen, q['key'])) for q in items]
        out.append(dict(**header(items), first='nominal', second='variant', **transitions(pairs)))
    return out


def compare(rows, a, b):
    require(a and b, 'comparison requires records from both methods')
    ca, cb = coverage(rows, a), coverage(rows, b)
    require((ca['method'], ca['label']) != (cb['method'], cb['label']), 'same method and label')
    require(
        not ({q['archive'] for q in a.values()} & {q['archive'] for q in b.values()}),
        'shared archive across methods',
    )
    out = []
    for items in buckets(rows):
        if items[0]['split'] == 'fault':
            continue
        pairs = [(bit(a, q['key']), bit(b, q['key'])) for q in items]
        out.append(dict(**header(items), first='A', second='B', **transitions(pairs)))
    return out


def report(data, rows, a, b=None):
    out = dict(
        format=data['format'],
        plan_sha256=data['plan_sha256'],
        protocol=data['protocol'],
        coverage=data['coverage'],
        evidence='offline archive consistency only',
        physics_replayed=False,
        methods={},
    )
    for name, v in [('A', a), ('B', b)]:
        if v is None:
            continue
        out['methods'][name] = dict(
            coverage=coverage(rows, v),
            groups=aggregate(rows, v),
            paired=by_variant(rows, v),
            outcomes=outcomes(rows, v),
        )
    if b is not None:
        out['comparison'] = compare(rows, a, b)
    return out
