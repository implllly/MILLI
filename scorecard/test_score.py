"""Offline regression tests. Synthetic arrays are in temporary directories only.
They exercise file handling and arithmetic, never claim a robot succeeded.
"""

from collections import Counter
from pathlib import Path
import json
import os
from tempfile import TemporaryDirectory
import sys
import unittest
from unittest.mock import patch
import numpy as np
if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from engine.milli_robots import robot_digest
from schedule import (
    CASE_FIELDS,
    BUILD,
    DEFAULTS,
    RUNNER,
    RELEASE,
    canonical,
    checksum,
    open_plan,
    registry,
    run_options,
    routing,
    save_plan,
    select,
    sensors,
    sha,
    stats,
    write,
    plan,
)
from summary import aggregate, compare, by_variant, transitions
from tracecheck import collect, verdict, archive
from score import demo


class Files(unittest.TestCase):
    def setUp(self):
        t = TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.temp = Path(t.name)
        self.p = DEFAULTS.copy()
        self.rows = select('dev', 2, 'ac')
        self.root = self.temp / 'runs'
        self.root.mkdir()

    def one(self, i=0, *, early=False, label='mock', path='case', arg=None):
        # Local format test, generated on demand and immediately discarded.
        folder = self.root / path
        folder.mkdir()
        r = self.rows[i]
        p = self.p
        interface = dict(version=p['revision'], arm=r['arm'], calibration={'robot_sha256': robot_digest(r['arm'])},
                         control_hand=routing(p, r)['control_hand'], cameras=sensors(p, r),
                         low=[-1.0]*7, high=[1.0]*7)
        write(folder / 'interface.json', interface)
        launch = dict(
            **routing(p, r),
            interface_sha=checksum(folder / 'interface.json'),
            runner=RUNNER,
            build=BUILD,
            release=RELEASE,
            revision=p['revision'],
            method='format_test:mock',
            label=label,
            budget='full-budget',
            capture=False,
            case={k: r[k] for k in CASE_FIELDS},
            options=run_options(p, r),
        )
        write(folder / 'launch.json', launch)
        pr = dict(**launch['options'], start=r['start'], cameras=sensors(p, r), reward='sparse')
        n = 2 if early else pr['horizon']
        actions = np.zeros((n, 7), dtype='<f8')
        dig = sha(str((actions.shape, actions.dtype.str)).encode() + actions.tobytes())
        obs = [sha(f'format-only-{r["key"]}-{j}'.encode()) for j in range(n + 1)]
        events = [
            dict(tick=i, planned=1, policy='direct', ms=1.0, hash=obs[i], request=None) for i in range(n)
        ]
        layout = f"fx2~{r['seed']}~{p['hand']}"
        options = dict(arm=r['arm'], precision='full', layout=layout, variant=r['variant'])
        rep = dict(
            seed=r['seed'],
            steps=n,
            queries=n,
            action_sha256=dig,
            observation_chain=sha(json.dumps(obs).encode()),
            config=dict(task=r['task'], protocol=pr, options=options, routing=routing(p, r)),
            metrics=dict(
                strict=False,
                fault='unreachable_pose' if early else '',
                detail=dict(checks=dict(carry=False)),
            ),
        )
        rewards = np.zeros(n, dtype='<f8')
        if early:
            rewards[-1] = -1
        if arg:
            arg(rep, actions, events)
        np.savez_compressed(
            folder / 'episode.npz',
            actions=actions,
            rewards=rewards,
            observations=np.array(obs, dtype='<U64'),
            events=json.dumps(events),
            report=json.dumps(rep),
        )
        write(folder / 'report.json', rep)
        value = dict(
            **launch,
            **verdict(rep, float(rewards[-1])),
            launch_sha=checksum(folder / 'launch.json'),
            archive=checksum(folder / 'episode.npz'),
            cameras=pr['cameras'],
            n_action=7,
            instruction='offline format check',
        )
        write(folder / 'result.json', value)
        return folder, value

    def test_bundled_references(self):
        a, b, c = demo()['records']
        self.assertEqual((a['last_reward'], a['strict'], a['failed']), (1.0, False, ['control']))
        self.assertEqual((b['last_reward'], b['strict']), (1.0, True))
        self.assertEqual(c['steps'], 2)

    def test_catalog(self):
        active = select('all')
        self.assertEqual(
            Counter(v['exclusion'] for v in registry().values()), {'': 934, 'ik': 5, 'view': 9}
        )
        s = stats(active)
        self.assertEqual(
            (s['tasks'], s['base_starts'], s['robot_tasks'], s['matched_layouts']), (33, 388, 45, 49)
        )
        self.assertEqual(stats(select('stress'))['stress_starts'], 56)
        self.assertEqual(
            stats(select('stress', 20, profile='r200'))['by_split'], {'test': 2, 'stress': 2}
        )
        self.assertEqual(stats(select('fault'))['by_split'], {'matched': 4, 'fault': 8})
        self.assertEqual(len(select('matched', 9)), 52)
        self.assertEqual(stats(select('base', capability='loosening'))['tasks'], 4)
        self.assertTrue(all(0 < r['seconds'] <= 225 for r in active))

    def test_document(self):
        out = self.temp / 'plan'
        save_plan(out, dict(suite='dev', task=2, arm='ac'), self.p)
        d, rows = open_plan(out)
        self.assertEqual(rows, self.rows)
        d['keys'].pop()
        (out / 'plan.json').write_text(canonical(d), encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'changed'):
            open_plan(out)
        out = self.temp / 'plan2'
        save_plan(out, dict(suite='base'), self.p)
        with (out / 'cases.csv').open('ab') as f:
            f.write(b'x')
        with self.assertRaisesRegex(ValueError, 'cases.csv'):
            open_plan(out)

    def test_registered_visual_settings(self):
        from milli_eval.cli import read_plan, worker_args

        out = self.temp / 'visual'
        with patch.dict(os.environ, MILLI_VISUAL_PROFILE='realistic', MILLI_VISUAL_SEED='42'):
            plan = save_plan(out, dict(suite='dev', task=2, arm='ac'), dict(self.p, views='active'))
            self.assertEqual(plan['robot_sha256'], {'ac': robot_digest('ac')})
            self.assertEqual(plan['release_sha256'], RELEASE)
            doc = read_plan(out)
            options = dict(doc['defaults'], key=doc['cases'][0]['key'], agent='test:make')
            command = worker_args('fixed', options, Path('out'))
            self.assertIn('--views=active', command)
            os.environ['MILLI_VISUAL_SEED'] = '43'
            with self.assertRaisesRegex(ValueError, 'visual settings'):
                read_plan(out)

    def test_robot_mismatch(self):
        folder, _ = self.one()
        interface = folder/'interface.json'
        launch = folder/'launch.json'
        data = json.loads(interface.read_bytes())
        data['calibration']['robot_sha256'] = '0'*64
        interface.write_text(canonical(data), encoding='utf-8')
        metadata = json.loads(launch.read_bytes())
        metadata['interface_sha'] = checksum(interface)
        launch.write_text(canonical(metadata), encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'robot model'):
            collect(self.root, self.rows, self.p)

    def test_contract(self):
        plan(dict(suite='test', task=1), dict(self.p, hz=100))
        with self.assertRaisesRegex(ValueError, 'clock'):
            plan(dict(suite='test', task=1), dict(self.p, hz=800))
        with self.assertRaisesRegex(ValueError, 'revision'):
            plan(dict(suite='matched', task=9), dict(self.p, revision='original'))
        self.assertEqual(sensors(self.p, select('matched', 9, 'piper')[0]), ['head', 'wrist'])
        with self.assertRaisesRegex(ValueError, 'empty'):
            select('matched', 4)
        with self.assertRaisesRegex(ValueError, 'empty'):
            select('specific', 2)
        self.assertEqual(sensors(dict(self.p, observation='state'), self.rows[0]), [])
        self.assertEqual(sensors(self.p, self.rows[0]), ['head', 'left_wrist', 'right_wrist'])
        for hand in ('left', 'right'):
            data, rows = plan(dict(suite='test', task=1, arm='ac'), dict(self.p, hand=hand))
            self.assertEqual(len(rows), 12)
            self.assertEqual(data['protocol']['hand'], hand)
            active = dict(data['protocol'], views='active')
            self.assertEqual(sensors(active, rows[0]), ['head', hand+'_wrist'])
        with self.assertRaisesRegex(ValueError, 'unavailable'):
            plan(dict(suite='matched', task=2, arm='ac'), dict(self.p, hand='left'))

    def test_hand_mismatch(self):
        self.one(arg=lambda r, a, e: r['config']['routing'].update(control_hand='right'))
        with self.assertRaisesRegex(ValueError, 'action hand'):
            collect(self.root, self.rows, self.p)

    def test_missing_and_early_stop(self):
        self.one()
        self.one(1, path='early', early=True)
        v = collect(self.root, self.rows, self.p)
        g = aggregate(self.rows, v)[0]
        self.assertEqual(
            [g[k] for k in ('missing', 'faults', 'failed', 'rate', 'lower', 'upper')],
            [2, 1, 2, None, 0.0, 0.5],
        )
        with self.assertRaisesRegex(ValueError, 'receipt'):
            collect(self.root, self.rows, self.p, True)
        with self.assertRaisesRegex(ValueError, 'options'):
            collect(self.root, self.rows, dict(self.p, observation='state'))

    def test_bad_chunks(self):
        self.one(arg=lambda r, a, e: e[3].update(hash='0' * 64))
        with self.assertRaisesRegex(ValueError, 'chunk'):
            collect(self.root, self.rows, self.p)

    def test_tampered_actions(self):
        folder, v = self.one(arg=lambda r, a, e: a.__setitem__((0, 5), 0.01))
        with self.assertRaisesRegex(ValueError, 'action hash'):
            archive(folder / 'episode.npz')

    def test_unknown_camera(self):
        self.one(arg=lambda r, a, e: r['config']['protocol'].update(cameras=['external']))
        with self.assertRaisesRegex(ValueError, 'cameras'):
            collect(self.root, self.rows, self.p)

    def test_wrong_variant(self):
        self.one(arg=lambda r, a, e: r['config']['options'].update(variant='inverted'))
        with self.assertRaisesRegex(ValueError, 'variant'):
            collect(self.root, self.rows, self.p)

    def test_claim(self):
        folder, v = self.one()
        v['strict'] = True
        (folder / 'result.json').write_text(canonical(v), encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'outcome'):
            collect(self.root, self.rows, self.p)

    def test_duplicate(self):
        self.one()
        self.one(path='two')
        with self.assertRaisesRegex(ValueError, 'duplicate'):
            collect(self.root, self.rows, self.p)

    def test_method(self):
        self.one()
        self.one(1, path='two', label='other')
        with self.assertRaisesRegex(ValueError, 'mixed method'):
            collect(self.root, self.rows, self.p)

    def test_budget(self):
        folder, v = self.one()
        p = folder / 'launch.json'
        x = json.loads(p.read_text(encoding='utf8'))
        x['budget'] = 'diagnostic'
        p.write_text(canonical(x), encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'diagnostic'):
            collect(self.root, self.rows, self.p)

    def test_receipt(self):
        folder, v = self.one()
        e = dict(
            verified=True,
            control_hand=v['control_hand'],
            cameras=v['cameras'],
            case=v['case']['key'],
            hash=v['archive'],
            steps=v['steps'],
            budget=v['budget'],
            strict=False,
        )
        f = folder / 'audit.json'
        write(f, e)
        self.assertTrue(collect(self.root, self.rows, self.p, True)[e['case']]['receipt'])
        e['strict'] = True
        f.write_text(canonical(e), encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'receipt'):
            collect(self.root, self.rows, self.p)

    def test_pairing(self):
        t = transitions([(True, True), (True, False), (False, True), (True, False)])
        self.assertEqual(
            [t[k] for k in ('n11', 'n10', 'n01', 'n00', 'delta_first_minus_second')], [1, 2, 1, 0, 0.25]
        )
        rows = select('stress', 2)
        a = {
            r['key']: dict(
                strict=r['split'] == 'test', receipt=False, method='a', label='x', archive='a' + r['key']
            )
            for r in rows
        }
        b = {k: dict(v, strict=False, method='b', archive='b' + k) for k, v in a.items()}
        self.assertEqual(by_variant(rows, a)[0]['n10'], 4)
        self.assertEqual(sum(r['n10'] for r in compare(rows, a, b)), 4)
        del a[rows[0]['key']]
        self.assertIsNone(by_variant(rows, a)[0]['delta_first_minus_second'])
        self.assertEqual(sum(r['missing_pairs'] for r in compare(rows, a, b)), 1)
        self.assertFalse(
            any('rate' in r for r in aggregate(select('fault'), {}) if r['split'] == 'fault')
        )


if __name__ == '__main__':
    unittest.main()
