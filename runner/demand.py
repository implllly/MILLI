"""Opt-in sparse RGB delivery. The native simulator still advances every tick."""
from collections.abc import Mapping
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from deferred_rgb import DeferredRGB
from runner.capture import ON_DEMAND as MODE
from precisionbench.core import Harness, fingerprint, snapshot


class Images(Mapping):
    """Key inspection is free. Isolate each caller from the renderer's cache."""
    def __init__(self, names, fetch):
        self._names = tuple(names)
        self._fetch = fetch
        self._seen = {}

    def __iter__(self):
        return iter(self._names)

    def __len__(self):
        return len(self._names)

    def __contains__(self, name):
        return name in self._names

    def __getitem__(self, name):
        if name not in self:
            raise KeyError(name)
        if name not in self._seen:
            self._seen[name] = snapshot(self._fetch(name))
        return self._seen[name]

    def copy(self):
        return dict(self)

    def __deepcopy__(self, memo):
        return snapshot(dict(self))


class Episode:
    """Stage the observation until the query (including any skill) has finished."""
    def __init__(self, env, *, stream=None, replay=None):
        self.raw = env
        self.inner = stream if stream is not None else env
        self.public = getattr(stream, "public", stream)
        self.states = stream if stream is not self.public else None
        self.replay = replay
        self.sensor = None

    def __getattr__(self, name):
        return getattr(self.raw, name)

    def detach(self):
        if self.sensor is not None:
            self.sensor.close()
            self.sensor = None

    def close(self):
        self.detach()
        self.raw.close()

    def specification(self):
        return dict(self.raw.specification(), exposure_mode=MODE)

    def reset(self, **kwargs):
        self.detach()
        obs, info = self.inner.reset(**kwargs)
        self.sensor = DeferredRGB(self.raw)
        self.exposure_ticks = []
        self.tick = 0
        return self._observe(obs, False), info

    def _observe(self, obs, terminal):
        _, stamp, self.load = self.sensor.observe(self.tick, obs)
        packet = self.pending = dict(obs, exposure_s=stamp)
        names = tuple(packet.pop("images"))
        self.deliveries = []
        self.render_s = 0.0
        if self.public is None and self.replay is None:
            # Direct Gym callers may keep an old observation. Bind its own
            # frozen state here, independently of subsequent step() calls.
            load, sensor = self.load, self.sensor

            def fetch(name):
                if self.sensor is not sensor:
                    raise RuntimeError("expired RGB observation")
                return load()[name]

            packet["images"] = Images(names, fetch)
        elif self.tick == 0 or terminal or (self.replay and self.tick in self.replay):
            packet["images"] = self.load()
            if self.replay is not None:
                for name, digest in self.replay.get(self.tick, {}).items():
                    rgb = np.ascontiguousarray(packet["images"][name])
                    if hashlib.sha256(rgb).hexdigest() != digest:
                        raise ValueError("replayed camera receipt mismatch")
        if terminal:
            self._commit()
        return packet

    def _commit(self):
        if self.public is not None:
            if "images" in self.pending:
                self.exposure_ticks.append(self.tick)
            self.public.push(self.pending)

    def step(self, action):
        self._commit()
        obs, reward, done, cut, info = self.inner.step(action)
        self.tick += 1
        return self._observe(obs, done or cut), reward, done, cut, info

    def read(self, name, delivery):
        start = time.monotonic()
        if "images" not in self.pending:
            self.pending["images"] = self.load()
        rgb = self.pending["images"][name]
        delivery["cameras"].append(name)
        delivery["rgb_sha256"][name] = hashlib.sha256(np.ascontiguousarray(rgb)).hexdigest()
        self.render_s += time.monotonic() - start
        return rgb


class Tap:
    def __init__(self, env, policy, role):
        self.env, self.policy, self.role = env, policy, role

    def reset(self):
        if hasattr(self.policy, "reset"):
            self.policy.reset()

    def act(self, obs):
        env = self.env
        names = tuple(env.protocol.cameras)
        if env.states is not None:
            from milli_eval.common import require_names
            names = env.states.selected
            selector = getattr(self.policy, "milli_cameras", None)
            if selector is not None:
                names = require_names(selector(env.tick, tuple(names)))
                if not set(names) <= set(env.states.selected):
                    raise ValueError("unavailable policy camera")
        delivery = dict(role=self.role, cameras=[], rgb_sha256={})
        env.deliveries.append(delivery)
        active = True

        def fetch(name):
            if not active:
                raise RuntimeError("read or copy RGB inside the policy callback")
            return env.read(name, delivery)

        obs["images"] = Images(names, fetch)
        try:
            return getattr(self.policy, "act", self.policy)(obs)
        finally:
            active = False


class DemandHarness(Harness):
    """Reuse native prediction, chunk validation, action queue and step limits."""
    def __init__(self, raw, stream, policy, skills):
        env = Episode(raw, stream=stream)
        if env.public is None or not env.public.on_demand:
            raise ValueError("on-demand evaluation requires sparse recording")
        super().__init__(env, Tap(env, policy, "policy"),
                         {k: Tap(env, v, k) for k, v in (skills or {}).items()})

    def predict(self):
        super().predict()
        # Image work moved into the callback. Exclude it from policy latency.
        self.inferences[-1] = max(0., self.inferences[-1] - self.env.render_s * 1000)
        self.hashes[-1] = fingerprint(self.env.pending)
        event = self.events[-1]
        event.update(hash=self.hashes[-1], deliveries=self.env.deliveries, ms=self.inferences[-1])
        if self.env.states is not None:
            self.env.states.calls.append(dict(tick=self.steps, deliveries=self.env.deliveries))

    def run(self, seed, save=None):
        try:
            info = super().run(seed)
            info["exposure_ticks"] = self.env.exposure_ticks
            if save is not None:
                with Path(save).open("xb") as f:
                    np.savez_compressed(f, actions=np.stack(self.actlog), rewards=np.array(self.rewards),
                                        observations=np.array(self.hashes),
                                        events=json.dumps(self.events, allow_nan=False),
                                        report=json.dumps(info, allow_nan=False))
            return info
        finally:
            self.env.detach()


def replay_episode(env, report, path):
    """Validate the sparse schedule before native replay hashes each rebuilt packet."""
    if report["config"]["exposure_mode"] != MODE:
        raise ValueError("unsupported exposure mode")
    n = report["steps"]
    expected = {0: {}, n: {}}
    protocol = report["config"]["protocol"]
    cursor = 0
    with np.load(path, allow_pickle=False) as ep:
        events = json.loads(str(ep["events"]))
        hashes = ep["observations"]
    for event in events:
        planned = event["planned"]
        if (event["tick"] != cursor or cursor >= n or hashes[cursor] != event["hash"]
                or type(planned) is not int or not 1 <= planned <= protocol["maximum_chunk"]):
            raise ValueError("invalid sparse policy query")
        roles = ["policy"] + ([event["request"]["name"]] if event["request"] else [])
        if roles != [d["role"] for d in event["deliveries"]]:
            raise ValueError("invalid camera delivery roles")
        for delivery in event["deliveries"]:
            names, receipts = delivery["cameras"], delivery["rgb_sha256"]
            if (len(names) != len(set(names)) or not set(names) == set(receipts) <= set(protocol["cameras"])):
                raise ValueError("invalid replay camera list")
            for name in names:
                if expected.setdefault(cursor, {}).setdefault(name, receipts[name]) != receipts[name]:
                    raise ValueError("conflicting camera receipts")
        cursor += planned
    if cursor < n or len(events) != report["queries"] or report["exposure_ticks"] != sorted(expected):
        raise ValueError("invalid sparse replay schedule")
    return Episode(env, replay=expected)
