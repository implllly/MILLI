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

ON_DEMAND = 'on-demand-v1'
DENSE_FORMAT = 'milli-stream-1'
SPARSE_FORMAT = 'milli-stream-2'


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
        self.on_demand = launch.get('exposure_mode') == ON_DEMAND
        self.description = encode(asdict(info))
        self.f = None
        self.frames = 0
        self.samples = 0
        self.last_time = None
        self.last_source = None
        self.last_clock = None
        self.columns = None
        self.pending = {}
        self.image_index = []
        self.flags = []

    def reset(self, *, seed):
        check(self.f is None, 'record each episode to a fresh directory')
        self.f = h5py.File(self.work, 'x', locking='best-effort')
        self.f.attrs['format'] = SPARSE_FORMAT if self.on_demand else DENSE_FORMAT
        if self.on_demand:
            # Interrupted episodes do not have a finalized launch/report group.
            self.f.attrs['stride'] = self.protocol.stride
        self.f.attrs['complete'] = False
        self.data = self.f.create_group('data')
        self.obs = self.data.create_group('observations')
        self.rgb = self.data.create_group('images')
        self.steps = self.data.create_dataset(
            'image_tick', (0,), maxshape=(None,), dtype='<i8', chunks=(128,)
        )
        self.cam = {}
        observation, info = self.inner.reset(seed=seed)
        # A deferred observation is committed by the harness after the policy
        # has finished reading it, before advancing the live environment.
        if not self.on_demand:
            self.push(observation)
        return observation, info

    def step(self, action):
        o, r, done, cut, info = self.inner.step(action)
        if not self.on_demand:
            self.push(o)
        self.flags.append((done, cut))
        return o, r, done, cut, info

    def specification(self):
        return self.inner.specification()

    def report(self):
        return self.inner.report()

    def push(self, o):
        im = o.get('images', {})
        if not self.on_demand or 'images' in o:
            check(set(im) == set(self.protocol.cameras), 'unregistered camera')
        check('time_s' in o and isinstance(o['instruction'], str), 'missing common fields')
        source = self.samples
        if self.on_demand:
            clock = float(o['time_s'][0])
            # A rejected pose ends the attempt at the previous physical tick.
            source -= int(clock == self.last_clock)
            self.last_clock = clock
            source -= source % self.protocol.stride
            if source == self.samples:
                self.stamp = float(o['time_s'][0])
            check(self.stamp == float(o['exposure_s'][0]), 'wrong logical exposure')
            check(self.samples or im, 'missing initial exposure')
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
            # A first read may lag its stride boundary. A terminal fault can
            # also share a timestamp with the preceding observation.
            new = source != self.last_source if self.on_demand else exposure != self.last_time
            if new:
                if not self.on_demand:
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
                self.steps[self.frames] = source
                self.frames += 1
                self.last_time = exposure
                self.last_source = source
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

    def finish(self, folder, strict, tape=None):
        self.flush()
        if tape is None:
            native = folder / 'episode.npz'
            with np.load(native, allow_pickle=False) as src:
                actions = src['actions']
                rewards = src['rewards']
                observations = src['observations']
                events_text = str(src['events'])
                report_text = str(src['report'])
                native_sha = digest(native)
        else:
            actions = np.asarray(tape['actions'])
            rewards = np.asarray(tape['rewards'])
            observations = np.asarray(tape['observations'])
            events_text = str(tape['events'])
            report_text = str(tape['report'])
            native_sha = None
        n = len(actions)
        check(
            n + 1 == self.samples and len(self.flags) == n and len(observations) == n + 1,
            'wrong count',
        )
        for key, data in (('actions', actions), ('rewards', rewards)):
            self.data.create_dataset(key, data=data)
        events = json.loads(events_text)
        if self.on_demand:
            check(self.image_index[-1] >= 0, 'missing terminal exposure')
            check(json.loads(report_text)['exposure_ticks'] ==
                  [i for i, frame in enumerate(self.image_index) if frame >= 0], 'exposure ticks')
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
        meta['events'] = events_text
        audit = self.f.create_group('audit')
        audit['report'] = report_text
        audit.attrs['strict'] = bool(strict)
        if native_sha is not None:
            audit.attrs['episode_sha256'] = native_sha
        audit['observation_digests'] = observations.astype('S64')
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
    check(bool(f.attrs['complete']) and f.attrs['format'] in (DENSE_FORMAT, SPARSE_FORMAT),
          'incomplete capture')
    data = f['data']
    check(0 <= i < len(data['image_index']), 'tick outside the episode')
    obs = {
        k: (v.asstr()[i] if v.dtype.kind == 'O' else np.asarray(v[i]))
        for k, v in data['observations'].items()
    }
    j = int(data['image_index'][i])
    check(-1 <= j < len(data['image_tick']), 'invalid frame reference')
    if j >= 0:
        obs['images'] = {name: a[j] for name, a in data['images'].items()}
    return obs


def _array_hash(value):
    a = np.ascontiguousarray(value)
    h = hashlib.sha256(str((a.shape, a.dtype.str)).encode())
    h.update(a)
    return h.hexdigest()


def _fingerprint(raw):
    """Match precisionbench.core.fingerprint without importing simulator code."""
    def content(z):
        if isinstance(z, dict):
            return {k: content(v) for k, v in z.items()}
        return _array_hash(z) if isinstance(z, np.ndarray) else z

    return hashlib.sha256(json.dumps(content(raw), sort_keys=True, allow_nan=False).encode()).hexdigest()


def sparse_layout(f):
    """Check even interrupted streams. Source ticks need not be delivery ticks."""
    data = f['data']
    stride = f.attrs['stride']
    check(isinstance(stride, (int, np.integer)) and stride > 0, 'invalid capture stride')
    check(all(data[k].ndim == 1 and data[k].dtype == np.dtype('<i8')
              for k in ('image_tick', 'image_index', 'query_tick')), 'invalid index columns')
    index = data['image_index'][:]
    count = len(index)
    obs = data['observations']
    check(count and index[0] == 0 and np.all(index >= -1) and
          all(len(v) == count for v in obs.values()), 'incomplete sparse observations')
    check(obs['time_s'].shape == obs['exposure_s'].shape == (count, 1), 'clock shape')
    clock = obs['time_s'][:, 0]
    check(np.isfinite(clock).all() and np.all(np.diff(clock[:-1]) > 0) and
          (count < 2 or clock[-1] >= clock[-2]), 'simulation clock')
    ticks = np.arange(count)
    if count > 1 and clock[-1] == clock[-2]:
        ticks[-1] = ticks[-2]
    sources = ticks // stride * stride
    check(np.array_equal(obs['exposure_s'][:, 0], clock[sources]), 'logical exposure clock')
    present = np.flatnonzero(index >= 0)
    ticks, frames = np.unique(sources[present], return_inverse=True)
    check(np.array_equal(data['image_tick'][:], ticks) and
          np.array_equal(index[present], frames), 'sparse image alignment')
    check(len(data['images']) and all(
        v.dtype == np.uint8 and v.ndim == 4 and v.shape[3] == 3 and len(v) == len(ticks)
        for v in data['images'].values()), 'incomplete RGB exposures')
    return present.tolist()


def verify_sparse(f, result, launch, report, events, digests):
    """Bind each sparse packet and camera receipt to the native episode."""
    data = f['data']
    check(f.attrs['format'] == SPARSE_FORMAT and f.attrs['complete'] and launch.get('capture') is True and
          launch.get('exposure_mode') == result.get('exposure_mode') ==
          report['config'].get('exposure_mode') == ON_DEMAND, 'exposure mode mismatch')
    protocol = report['config']['protocol']
    check(launch['options']['stride'] == f.attrs['stride'] == protocol['stride'],
          'capture stride mismatch')
    present = sparse_layout(f)
    n = len(digests) - 1
    rec = result['recording']
    check(n == report['steps'] == result['steps'] == rec['action_count'] == len(data['actions']) and
          n + 1 == len(data['image_index']) == rec['observation_count'] and
          len(data['image_tick']) == rec['image_sets'] and
          rec['cameras'] == result['cameras'] and rec['file'] == 'observations.h5', 'capture summary')
    check(report['exposure_ticks'] == present and all(type(t) is int for t in report['exposure_ticks'])
          and present[-1] == n, 'exposure tick manifest')
    term, cut = data['terminated'][:], data['truncated'][:]
    fault = bool(report['metrics'].get('fault'))
    ended = fault or bool(report['metrics'].get('success'))
    check(n > 0 and term.shape == cut.shape == (n,) and term.dtype == cut.dtype == np.dtype(bool)
          and not term[:-1].any() and not cut[:-1].any() and bool(term[-1]) == ended
          and bool(cut[-1]) != ended and (ended or n == protocol['horizon']), 'episode boundary')
    check(_array_hash(data['actions'][:]) == report['action_sha256'] == result['action_sha256']
          and _fingerprint(digests.tolist()) == report['observation_chain'] == result['observation_chain'],
          'trajectory digest')
    check(json.loads(f['meta/events'][()]) == events and
          len(events) == report['queries'] and
          data['query_tick'][:].tolist() == [e['tick'] for e in events], 'query history')
    expected = {0, n}
    cursor = 0
    for e in events:
        tick = e['tick']
        check(type(tick) is int and tick == cursor < n and e['hash'] == digests[tick] and
              type(e['planned']) is int and 1 <= e['planned'] <= protocol['maximum_chunk'],
              'invalid policy query')
        cursor += e['planned']
        request = e['request']
        check((request is None and e['policy'] == 'direct') or
              (request and request['name'] == e['policy'] and request['execute'] == e['planned']),
              'skill dispatch')
        roles = ['policy'] + ([request['name']] if request else [])
        check([d['role'] for d in e['deliveries']] == roles, 'invalid delivery roles')
        for delivery in e['deliveries']:
            names = delivery['cameras']
            receipts = delivery['rgb_sha256']
            check(isinstance(receipts, dict) and isinstance(names, list) and len(set(names)) == len(names) and
                  set(names) == set(receipts) <= set(rec['cameras']), 'invalid camera receipt')
            if names:
                expected.add(tick)
    check(cursor >= n and sorted(expected) == present, 'image requests and exposures disagree')
    requests = {e['tick']: e['deliveries'] for e in events}
    for i, digest_value in enumerate(digests):
        raw = packet(f, i)
        check(_fingerprint(raw) == digest_value, 'sensor readback ' + str(i))
        for delivery in requests.get(i, ()):
            for name, receipt in delivery['rgb_sha256'].items():
                check(hashlib.sha256(raw['images'][name].tobytes()).hexdigest() == receipt,
                      'RGB receipt mismatch at tick ' + str(i))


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
        launch = json.loads((folder / 'launch.json').read_bytes())
        check(json.loads(f['meta/launch'].asstr()[()]) == launch, 'launch')
        if 'control_hand' in result:
            interface = json.loads(f['meta/interface'].asstr()[()])
            check(interface == json.loads((folder / 'interface.json').read_bytes()),
                  'policy interface changed')
            check(interface['cameras'] == result['cameras'] and
                  interface['control_hand'] == result['control_hand'], 'hand or camera registration')
        d = f['data']
        n = len(ep['actions'])
        check(
            ep['actions'].dtype.kind in 'fiu' and np.isfinite(ep['actions']).all(),
            'non-finite action',
        )
        check(
            ep['rewards'].dtype.kind in 'fiu' and np.isfinite(ep['rewards']).all(),
            'non-finite reward',
        )
        check(
            len(d['image_index']) == n + 1 and all(len(v) == n + 1 for v in d['observations'].values()),
            'observations',
        )
        for name, values in d['observations'].items():
            if values.dtype.kind in 'fc':
                check(np.isfinite(values[:]).all(), 'non-finite observation: ' + name)
        check(
            np.array_equal(d['actions'][:], ep['actions'])
            and np.array_equal(d['rewards'][:], ep['rewards']),
            'motion',
        )
        digests = ep['observations']
        check(np.array_equal(f['audit/observation_digests'][:], digests.astype('S64')), 'history')
        check(set(result['cameras']) == set(d['images']), 'sensors')
        frames = len(d['image_tick'])
        check(all(len(v) == frames for v in d['images'].values()), 'inconsistent cameras')
        check(len(d['terminated']) == len(d['truncated']) == n, 'episode boundary')
        index = d['image_index'][:]
        report = json.loads(str(ep['report']))
        if (f.attrs['format'] == SPARSE_FORMAT or 'exposure_mode' in launch or
                'exposure_mode' in result or 'exposure_mode' in report.get('config', {})):
            check(result['launch_sha'] == digest(folder / 'launch.json') and
                  all(result[k] == v for k, v in launch.items()), 'launch metadata')
            check(report == json.loads((folder / 'report.json').read_bytes()), 'archived report')
            verify_sparse(f, result, launch, report, json.loads(str(ep['events'])), digests)
            ticks = list(range(n + 1))
        elif frames:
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
        if f.attrs['format'] != SPARSE_FORMAT:
            ticks = list(range(n + 1))
            for i in ticks:
                check(_fingerprint(packet(f, i)) == digests[i], 'sensor readback ' + str(i))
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
