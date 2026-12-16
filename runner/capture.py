"""Opt-in, lossless public-observation spool for a single MILLI episode.

The recorder follows observation timestamps. It never asks for additional images,
never steps a second environment and never sends scoring information to a policy.
"""

import json
from dataclasses import asdict
import hashlib
from pathlib import Path

import h5py
import numpy as np


def check(ok, msg):
    if not ok:
        raise ValueError(msg)


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def encode(v):
    return json.dumps(
        v,
        ensure_ascii=False,
        sort_keys=True,
        allow_nan=False,
        default=lambda a: a.tolist() if isinstance(a, (np.ndarray, np.generic)) else asdict(a),
    )


class Stream:
    """Keep simulator-owned arrays out of callbacks, recording exactly reset and step outputs."""

    def __init__(self, env, folder, info, launch):
        self.inner = env
        self.protocol = env.protocol
        self.action_space = env.action_space
        self.path = folder / 'observations.h5'
        self.work = folder / 'observations.h5.partial'
        self.launch = launch
        self.description = encode(asdict(info))
        self.f = None
        self.frames = 0
        self.samples = 0
        self.last_time = None
        self.columns = None
        self.pending = {}
        self.image_index = []
        self.flags = []

    def reset(self, *, seed):
        check(self.f is None, 'record each episode to a fresh directory')
        self.f = h5py.File(self.work, 'x', locking='best-effort')
        self.f.attrs['format'] = 'milli-stream-1'
        self.f.attrs['complete'] = False
        self.data = self.f.create_group('data')
        self.obs = self.data.create_group('observations')
        self.rgb = self.data.create_group('images')
        self.steps = self.data.create_dataset(
            'image_tick', (0,), maxshape=(None,), dtype='<i8', chunks=(128,)
        )
        self.cam = {}
        observation, info = self.inner.reset(seed=seed)
        self.push(observation)
        return observation, info

    def step(self, action):
        o, r, done, cut, info = self.inner.step(action)
        self.push(o)
        self.flags.append((done, cut))
        return o, r, done, cut, info

    def specification(self):
        return self.inner.specification()

    def report(self):
        return self.inner.report()

    def push(self, o):
        im = o.get('images', {})
        check(set(im) == set(self.protocol.cameras), 'unregistered camera')
        check('time_s' in o and isinstance(o['instruction'], str), 'missing common fields')
        keys = sorted(set(o) - {'images'})
        if self.columns is None:
            self.columns = {}
            for key in keys:
                value = o[key]
                check('/' not in key, 'invalid key')
                if isinstance(value, str):
                    dtype = h5py.string_dtype('utf-8')
                    tail = ()
                else:
                    check(
                        isinstance(value, np.ndarray) and value.dtype.kind in 'fiub',
                        'unexpected vector ' + key,
                    )
                    tail = value.shape
                    dtype = value.dtype
                self.columns[key] = self.obs.create_dataset(
                    key, shape=(0, *tail), maxshape=(None, *tail), dtype=dtype, chunks=(128, *tail)
                )
                self.pending[key] = []
        check(keys == list(self.columns), 'observation keys changed')
        for key in keys:
            v = o[key]
            self.pending[key].append(v if isinstance(v, str) else v.copy())
        if im:
            exposure = float(o['exposure_s'][0])
            if exposure != self.last_time:
                check(self.last_time is None or exposure > self.last_time, 'nonmonotonic exposure')
                for key, a in im.items():
                    check(a.ndim == 3 and a.shape[2] == 3 and a.dtype == np.uint8, 'RGB contract')
                    if key not in self.cam:
                        self.cam[key] = self.rgb.create_dataset(
                            key,
                            (0, *a.shape),
                            maxshape=(None, *a.shape),
                            chunks=(1, *a.shape),
                            dtype='u1',
                            compression='gzip',
                            compression_opts=1,
                        )
                    d = self.cam[key]
                    check(d.shape[1:] == a.shape, 'image size changed')
                    d.resize(self.frames + 1, axis=0)
                    d[self.frames] = a
                self.steps.resize(self.frames + 1, axis=0)
                self.steps[self.frames] = self.samples
                self.frames += 1
                self.last_time = exposure
            self.image_index.append(self.frames - 1)
        else:
            self.image_index.append(-1)
        self.samples += 1
        if self.samples % 128 == 0:
            self.flush()

    def flush(self):
        for k, v in self.pending.items():
            if v:
                d = self.columns[k]
                i = d.shape[0]
                d.resize(i + len(v), axis=0)
                d[i:] = v
                v.clear()

    def finish(self, folder, strict):
        self.flush()
        native = folder / 'episode.npz'
        with np.load(native, allow_pickle=False) as src:
            n = len(src['actions'])
            check(
                n + 1 == self.samples and len(self.flags) == n and len(src['observations']) == n + 1,
                'wrong count',
            )
            for key in ('actions', 'rewards'):
                self.data.create_dataset(key, data=src[key])
            events = json.loads(str(src['events']))
            self.data.create_dataset(
                'query_tick', data=np.array([e['tick'] for e in events], dtype='<i8')
            )
            self.data.create_dataset('image_index', data=np.asarray(self.image_index, dtype='<i8'))
            flags = np.asarray(self.flags, dtype=bool)
            check(not flags[:-1].any() and flags[-1].any(), 'expected one episode boundary')
            self.data.create_dataset('terminated', data=flags[:, 0])
            self.data.create_dataset('truncated', data=flags[:, 1])
            meta = self.f.create_group('meta')
            meta['interface'] = self.description
            meta['launch'] = encode(self.launch)
            meta['events'] = str(src['events'])
            audit = self.f.create_group('audit')
            audit['report'] = str(src['report'])
            audit.attrs['strict'] = bool(strict)
            audit.attrs['episode_sha256'] = digest(native)
            audit['observation_digests'] = src['observations'].astype('S64')
        self.f.attrs['complete'] = True
        self.close()
        check(not self.path.exists(), 'refusing to replace a capture')
        self.work.rename(self.path)
        return dict(
            file=self.path.name,
            sha256=digest(self.path),
            observation_count=self.samples,
            image_sets=self.frames,
            action_count=n,
            cameras=list(self.protocol.cameras),
        )

    def close(self):
        if self.f is not None:
            self.f.close()


def packet(f, i):
    """Read the public observation at tick i. Works without the simulator."""
    check(bool(f.attrs['complete']) and f.attrs['format'] == 'milli-stream-1', 'incomplete capture')
    data = f['data']
    check(0 <= i < len(data['image_index']), 'tick outside the episode')
    obs = {
        k: (v.asstr()[i] if v.dtype.kind == 'O' else np.asarray(v[i]))
        for k, v in data['observations'].items()
    }
    j = int(data['image_index'][i])
    if j >= 0:
        obs['images'] = {name: a[j] for name, a in data['images'].items()}
    return obs


def check_file(folder):
    """Offline integrity and alignment, with no physics or image generation."""
    folder = Path(folder)
    path = folder / 'observations.h5'
    result = json.loads((folder / 'result.json').read_bytes())
    check(result['recording']['sha256'] == digest(path), 'changed capture')
    with (
        h5py.File(path, 'r', locking='best-effort') as f,
        np.load(folder / 'episode.npz', allow_pickle=False) as ep,
    ):
        check(
            f['audit'].attrs['episode_sha256'] == digest(folder / 'episode.npz') == result['archive'],
            'wrong episode',
        )
        check(f['audit']['report'].asstr()[()] == str(ep['report']), 'report')
        check(bool(f['audit'].attrs['strict']) is result['strict'], 'verdict')
        check(
            json.loads(f['meta/launch'].asstr()[()])
            == json.loads((folder / 'launch.json').read_bytes()),
            'launch',
        )
        if 'control_hand' in result:
            interface = json.loads(f['meta/interface'].asstr()[()])
            check(interface == json.loads((folder / 'interface.json').read_bytes()),
                  'policy interface changed')
            check(interface['cameras'] == result['cameras'] and
                  interface['control_hand'] == result['control_hand'], 'hand or camera registration')
        d = f['data']
        n = len(ep['actions'])
        check(
            len(d['image_index']) == n + 1 and all(len(v) == n + 1 for v in d['observations'].values()),
            'observations',
        )
        check(
            np.array_equal(d['actions'][:], ep['actions'])
            and np.array_equal(d['rewards'][:], ep['rewards']),
            'motion',
        )
        check(
            np.array_equal(f['audit/observation_digests'][:], ep['observations'].astype('S64')),
            'history',
        )
        check(set(result['cameras']) == set(d['images']), 'sensors')
        frames = len(d['image_tick'])
        check(all(len(v) == frames for v in d['images'].values()), 'inconsistent cameras')
        check(len(d['terminated']) == len(d['truncated']) == n, 'episode boundary')
        index = d['image_index'][:]
        if frames:
            times = d['observations']['exposure_s'][:, 0]
            starts = np.flatnonzero(np.r_[True, np.diff(times) > 0])
            check(
                np.array_equal(starts, d['image_tick'][:])
                and np.array_equal(np.searchsorted(starts, np.arange(n + 1), side='right') - 1, index),
                'alignment',
            )
            check(np.array_equal(times, times[starts][index]), 'stale image')
        else:
            check(np.all(index == -1), 'unexpected image')
        ticks = sorted(set([0, min(1, n), n]))
        for i in ticks:
            raw = packet(f, i)

            def content(z):
                if isinstance(z, dict):
                    return {k: content(v) for k, v in z.items()}
                if not isinstance(z, np.ndarray):
                    return z
                a = np.ascontiguousarray(z)
                return hashlib.sha256(str((a.shape, a.dtype.str)).encode() + a.tobytes()).hexdigest()

            h = hashlib.sha256(
                json.dumps(content(raw), sort_keys=True, allow_nan=False).encode()
            ).hexdigest()
            check(h == ep['observations'][i], 'sensor readback ' + str(i))
        return dict(
            case=result['case']['key'],
            budget=result['budget'],
            strict=result['strict'],
            steps=n,
            observations=n + 1,
            image_sets=frames,
            cameras=result['cameras'],
            control_hand=result.get('control_hand'),
            matched_ticks=ticks,
            mode=result['options']['observation'],
            access='file only',
        )


if __name__ == '__main__':
    import sys

    print(json.dumps(check_file(sys.argv[1]), indent=2))
