"""Regression checks for registered AC-One cameras and action routing.

Run with 'milli python tools/check_views.py'. Add --rgb to render the two
RJ45 starts, or --all to exercise both hands on all 60 base connectors.
These checks never run an assembly policy or compute a task score.
"""
import argparse
from contextlib import closing
import csv

import numpy as np

from milli_sim import ROOT, session

VIEWS = ('head', 'left_wrist', 'right_wrist')


def index(path):
    with (ROOT / path).open(encoding='utf-8-sig', newline='') as file:
        records = list(csv.DictReader(file))
    by_key = {r['key']: r for r in records}
    assert len(by_key) == len(records)
    return by_key


def check_registry(wc):
    rows = index('runner/data/camera-map.csv')
    scored = index('scorecard/registry.csv')
    assert rows.keys() == scored.keys() == wc.index().keys()
    counts = [0, 0, 0]
    for key, trial in wc.index().items():
        r, s = rows[key], scored[key]
        assert r['sensors'] == s['cameras']
        for k in ('control_hand', 'available_hands'):
            assert r[k] == s[k]
        if not trial.usable:
            assert not r['sensors'] and not r['control_hand'] and not r['available_hands']
            counts[2] += 1
            continue
        cams = tuple(r['sensors'].split(' + '))
        assert r['control_hand'] in r['available_hands'].split()
        if trial.arm == 'ac':
            assert cams == VIEWS
            if trial.track == 'base' and trial.station in (1, 2, 3):
                assert r['available_hands'] == 'left right'
            counts[0] += 1
        else:
            assert len(cams) == 2 and r['control_hand'] == 'single'
            counts[1] += 1
    assert counts == [686, 248, 14], counts
    print('registered AC-One / single-arm / excluded', *counts)
    return rows


def check_interface(trial, route, selected, render):
    from milli_link.contract import public, signature

    with closing(trial.open(hand=route, observation='rgb_proprio', width=128,
                            samples=1, render_threads=1, horizon=1)) as env:
        port = env.interface()
        assert port.control_hand == env.control_hand == selected
        assert port.cameras == VIEWS
        assert signature(public(port))['control_hand'] == selected
        assert len(port.low) == (14 if selected == 'both' else 7)
        if selected != 'both':
            assert port.calibration["wrist"] == selected + '_wrist'
            assert port.calibration["joints"][0] == selected + '_j1'
        if render:
            obs, _ = env.reset()
            images = obs['images']
            assert tuple(images) == VIEWS
            assert all(im.shape == (96, 128, 3) and im.dtype == np.uint8 and im.std() > 1
                       for im in images.values())
            assert not np.array_equal(images['left_wrist'], images['right_wrist'])
            assert obs['exposure_s'][0] == 0


def check_motion(trial, hand):
    from precisionbench.catalog import hold

    with closing(trial.open(observation='proprio', hand=hand, horizon=1)) as env:
        obs, _ = env.reset()
        model, data = env.a.m, env.a.d
        idx = model.joint(hand + '_j1').qposadr.item()
        assert obs['q'][0] == data.qpos[idx]
        assert env.control_hand == hand and len(obs['q']) == 6
        cmd = hold(obs)
        cmd[0] += .015 if cmd[0] < env.action_space.high[0] - .1 else -.015
        cmd[6] -= .001

        def camera_poses():
            return np.array([np.r_[data.camera(c).xpos, data.camera(c).xmat] for c in VIEWS])

        before = camera_poses()
        after, _, terminated, truncated, _ = env.step(cmd)
        motion = np.linalg.norm(camera_poses() - before, axis=1)
        assert truncated and not terminated and not env.report().get('fault')
        assert abs(data.ctrl[idx] - cmd[0]) < 1e-9
        assert abs(after['target_gripper'][0] - cmd[6]) < 1e-9
        assert after['q'][0] == data.qpos[idx] and abs(after['q'][0] - obs['q'][0]) > 1e-6
        active, parked = (1, 2) if hand == 'left' else (2, 1)
        assert motion[0] < 1e-12 and motion[active] > 1e-5, (trial.key, hand, motion)
        assert motion[parked] < motion[active] * .01, (trial.key, hand, motion)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--rgb', action='store_true')
    p.add_argument('--all', action='store_true')
    args = p.parse_args()
    with session() as wc:
        rows = check_registry(wc)
        motion_count = 0
        for key, trial in wc.schedule(arm='ac').items():
            if trial.track == 'base' and trial.station in (1, 2, 3):
                sample = key.endswith('-n08')
                if sample:
                    check_interface(trial, 'auto', rows[key]['control_hand'], False)
                if sample or args.all:
                    for hand in ('left', 'right'):
                        if sample:
                            check_interface(trial, hand, hand, trial.station == 1 and args.rgb)
                        check_motion(trial, hand)
                        motion_count += 1
        assert motion_count == (120 if args.all else 6)
        for key in ('base/04-ac-n08', 'base/09-ac-n08', 'base/10-ac-n08',
                    'icsp/centre/01/ac', 'usb_c/common/04/ac'):
            check_interface(wc.index()[key], 'auto', rows[key]['control_hand'], False)
        for key, hand in (('usb_c/common/04/ac', 'left'), ('base/04-ac-n08', 'left'),
                          ('base/10-ac-n08', 'right'), ('base/01-panda-n08', 'left')):
            try:
                with closing(wc.index()[key].open(observation='proprio', hand=hand)):
                    raise AssertionError((key, 'silently changed control hand'))
            except ValueError:
                pass
        with closing(wc.index()['base/01-ac-n08'].open(observation='proprio')) as env:
            try:
                env.reset(seed=env.trial.seed + 1)
                raise AssertionError('fixed case allowed fixture resampling')
            except ValueError:
                pass
        print(motion_count, 'motion checks passed. RGB resets:', 2 if args.rgb else 0)


if __name__ == '__main__':
    main()
