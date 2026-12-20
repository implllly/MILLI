"""Capture actual post-integration states without driving the simulator or renderer."""
from contextlib import nullcontext
from dataclasses import replace
import hashlib
import os
from pathlib import Path

import h5py
import numpy as np

from . import STATE_FORMAT
from .common import TASKS, dumps, require, require_names, save, sha, task_name


def policy_session(policy):
    """Let a remote policy release resources on success and on rollout errors."""
    session = getattr(policy, "milli_episode", None)
    return session() if session is not None else nullcontext()


def policy_interface(port, args):
    """Only restrict delivery to an explicit subset. Preserve the native interface for audit."""
    names = getattr(args, "input_cameras", None)
    if names is None:
        return port
    selected = require_names(names)
    require(set(selected) <= set(port.cameras), f"requested cameras outside rig {port.cameras}")
    return replace(port, cameras=selected)


def _plant(env):
    # Reacquire after reset. Several industrial stations replace the model on a draw.
    env = getattr(env, "native", None) or env
    env = getattr(env, "unwrapped", env)
    if hasattr(env, "a"):
        plant = env.a
        if getattr(env, "s", None) is not None and hasattr(env.s, "d"):
            require(env.s.d is plant.d, "ambiguous live simulator data")
        return plant.m, plant.d
    return env.m, env.d


# Supplemental observations live in the private, hash-bound state archive.
# Do not alter native reports: native replay compares every recorded field.
METER_TASKS = (TASKS[1], *TASKS[23:30])


def terminal_meter(env, task):
    """Read the native witness once after termination. Never step or command the plant."""
    env = getattr(env, "native", None) or env
    env = getattr(env, "unwrapped", env)
    if task == "rj45":
        # Same clock, approach and 100 ms window as precisionbench/ethernet.py
        # and ethernet/cert.py. In particular, the very last pose is insufficient.
        s = env.s
        if env.fault or not s.meter.parts:
            return {}
        raw = s.meter.signal()
        after = env.clock0
        if env.protocol.start == "feed":
            entry = np.flatnonzero(raw[:, 1] > -23.)
            after = raw[entry[0], 0] if len(entry) else raw[-1, 0]
        terminal = raw[-round(.1 / s.m.opt.timestep):]
        moving = raw[raw[:, 0] >= after - 1e-5]
        if not len(moving):
            return {}
        return dict(**getattr(env, "pull_meter", {}),
                    solver_limit=int(s.m.opt.iterations),
                    solver_warning=bool(s.d.warning.number.any()),
                    seating=dict(min_depth_mm=float(terminal[:, 1].min()),
                                 max_depth_mm=float(terminal[:, 1].max()),
                                 tab_abs_deg=float(abs(terminal[:, 4]).max()),
                                 tab_min_deg=float(moving[:, 4].min())))
    raw = env.raw[:env.cursor]
    if not len(raw):
        return {}
    limit = env.a.m.opt.iterations
    if task in TASKS[23:26] and raw.shape[1] == 128:
        return dict(solver_ok=bool(raw[:, 111].max() < limit))
    if task in TASKS[26:30] and raw.shape[1] == 160:
        late = raw[-round(.15 / env.c.dt):]
        return dict(solver_ok=bool(raw[:, 22].max() < limit),
                    overlap_ok=bool(raw[:, 16].max() < .000045 and late[:, 16].max() < .000008))
    return {}


def model_bytes(m):
    import mujoco as mj
    out = np.zeros(mj.mj_sizeModel(m), np.uint8)
    mj.mj_saveModel(m, None, out)
    return out


def integration(m, d, mask):
    import mujoco as mj
    state = np.empty(mj.mj_stateSize(m, mask), np.float64)
    mj.mj_getState(m, d, state, mask)
    require(np.isfinite(state).all(), "non-finite integration state")
    return state


def poses(m, scratch, state, mask):
    """mj_step may leave pre-integration xpos in the live data. Derive poses on a copy."""
    import mujoco as mj
    mj.mj_setState(m, scratch, state, mask)
    mj.mj_kinematics(m, scratch)
    h = hashlib.sha256(scratch.xpos.tobytes())
    h.update(scratch.xquat.tobytes())
    return h.hexdigest()


class InputBoundary:
    """Deliver the selected raw RGB packet. Skills can select different views at a query."""
    def __init__(self, policy, log, role):
        self.policy, self.log, self.role = policy, log, role

    def reset(self):
        if hasattr(self.policy, "reset"):
            self.policy.reset()

    def act(self, obs):
        images = obs.get("images", {})
        tick = self.log.count - 1
        names = self.log.selected
        selector = getattr(self.policy, "milli_cameras", None)
        if selector is not None:
            names = require_names(selector(tick, tuple(names)))
        require(set(names) <= set(self.log.selected) and set(names) <= set(images),
                "unavailable policy camera")
        if "images" in obs:
            obs["images"] = {k: images[k] for k in names}
        if not self.log.calls or tick != self.log.calls[-1]["tick"]:
            self.log.calls.append(dict(tick=tick, deliveries=[]))
        self.log.calls[-1]["deliveries"].append(dict(
            role=self.role, cameras=list(names),
            rgb_sha256={name: self.log.exposure[name] for name in names}))
        return getattr(self.policy, "act", self.policy)(obs)

    def __getattr__(self, key):
        return getattr(self.policy, key)


class PhysicalStream:
    """Private sidecar for a regular lossless observation stream."""
    def __init__(self, public, selected, renderer):
        self.renderer = renderer
        self.public = public
        self.protocol, self.action_space = public.protocol, public.action_space
        self.root = public.path.parent
        self.partial = self.root / "states.h5.partial"
        self.f = None
        self.count = 0
        self.calls, self.rows = [], []
        self.selected = require_names(selected)

    def reset(self, *, seed):
        import mujoco as mj
        obs, info = self.public.reset(seed=seed)
        self.model, self.live = _plant(self.public.inner)
        self.scratch = mj.MjData(self.model)
        self.mask = int(mj.mjtState.mjSTATE_INTEGRATION)
        self.f = h5py.File(self.partial, "x", locking="best-effort")
        b = model_bytes(self.model)
        self.model_hash = hashlib.sha256(b).hexdigest()
        self.base_sizes = self.model.geom_size.copy()
        self.geometry = None
        self.f.attrs.update(format=STATE_FORMAT, mujoco=mj.__version__, mask=self.mask,
                            model_sha256=self.model_hash, complete=False, allowed=dumps(self.selected),
                            receipts="rgb-sha256/1")
        self.f.create_dataset("model", data=b, compression="gzip", compression_opts=1)
        width = mj.mj_stateSize(self.model, self.mask)
        self.ds = {}
        for name, size, dtype in (("state", (width,), "<f8"), ("time_s", (), "<f8"),
                                  ("sha256", (), "S64"), ("poses_sha256", (), "S64"),
                                  ("size_sha256", (), "S64")):
            self.ds[name] = self.f.create_dataset(name, (0, *size), maxshape=(None, *size),
                chunks=(min(64, max(1, 1048576 // (width*8))), *size), dtype=dtype,
                compression="gzip", compression_opts=1, shuffle=True)
        self.push(obs)
        return obs, info

    def push(self, obs):
        m, d = _plant(self.public.inner)
        require(m is self.model and d is self.live, "physics instance changed during rollout")
        x = integration(m, d, self.mask)
        digest = hashlib.sha256(x.astype("<f8", copy=False)).hexdigest()
        # Harness snapshots these same arrays, then limits the keys at delivery.
        # Hash outside the timed policy callback, including a reused exposure.
        if not self.public.on_demand:
            images = obs.get("images", {})
            self.exposure = {name: hashlib.sha256(np.ascontiguousarray(images[name])).hexdigest()
                             for name in self.selected}
        else:
            # Keep the last physics boundary for interrupted calls. Until
            # the callback returns, its camera reads are not a completed query.
            self.boundary = {k: v for k, v in obs.items() if k != "images"}
        # O-ring cross sections change with strain. MuJoCo keeps geom_size in
        # mjModel, outside mjSTATE_INTEGRATION. Store sparse, absolute deltas
        # against the original MJB so every tick is independently seekable.
        sizes = m.geom_size
        if not np.array_equal(sizes.view(np.uint64), self.base_sizes.view(np.uint64)):
            if self.geometry is None:
                self.geometry = self.f.create_group("geometry")
            idx = np.flatnonzero(np.any(sizes.view(np.uint64) != self.base_sizes.view(np.uint64), axis=1))
            patch = np.empty(len(idx), dtype=[("index", "<i4"), ("size", "<f8", (3,))])
            patch["index"], patch["size"] = idx, sizes[idx]
            self.geometry.create_dataset(str(self.count), data=patch)
        self.rows.append((x, float(obs["time_s"][0]), digest, poses(m, self.scratch, x, self.mask),
                          hashlib.sha256(sizes.tobytes()).hexdigest()))
        self.count += 1
        if len(self.rows) >= 64:
            self.flush()

    def flush(self):
        if self.rows:
            for ds, col in zip(self.ds.values(), zip(*self.rows)):
                i = ds.shape[0]
                ds.resize(self.count, axis=0)
                ds[i:] = np.asarray(col, dtype=ds.dtype)
            self.rows.clear()

    def step(self, action):
        result = self.public.step(action)
        self.push(result[0])
        return result

    def report(self):
        return self.public.report()

    def specification(self):
        return self.public.specification()

    def finish(self, folder, strict):
        meta = self.public.finish(folder, strict)
        try:
            return self.finalize(meta, folder)
        except Exception as exc:
            # The score and the public recording have already been committed.
            # Keep them, quarantine the unfinished state trace and fail coverage.
            import traceback
            traceback.print_exc()
            meta["state_error"] = type(exc).__name__
            return meta

    def finalize(self, meta, folder):
        self.flush()
        require(meta["observation_count"] == self.count, "state count mismatch")
        expected = self.model_hash
        if self.geometry is not None:
            import mujoco as mj
            check = mj.MjModel.from_binary_path("model.mjb", assets={"model.mjb": self.f["model"][:].tobytes()})
            check.geom_size[:] = self.model.geom_size
            expected = hashlib.sha256(model_bytes(check)).hexdigest()
        require(hashlib.sha256(model_bytes(self.model)).hexdigest() == expected,
                "unrecorded compiled model changes")
        with h5py.File(self.public.path, "r") as obs:
            require(obs["data/query_tick"][:].tolist() == [c["tick"] for c in self.calls],
                    "unmatched policy request")
            require(np.array_equal(self.ds["time_s"][:], obs["data/observations/time_s"][:, 0]),
                    "state/observation clock mismatch")
        self.f["requests"] = dumps(self.calls)
        task = task_name(self.public.launch["case"])
        if task in METER_TASKS:
            extra = terminal_meter(self.public.inner, task)
            if extra:
                self.f.attrs["meter_v2"] = dumps(dict(task=task, detail=extra))
        from .optics import freeze
        try:
            freeze(self.f, self.public.inner, self.model, self.renderer)
        except Exception as exc:
            # Scene decoration cannot invalidate an already scored episode.
            if "optics" in self.f:
                del self.f["optics"]
            self.f.attrs["optics_error"] = type(exc).__name__
        self.f.attrs.update(complete=True, episode_sha256=sha(folder/"episode.npz"),
                            observation_sha256=meta["sha256"], count=self.count)
        self.f.close()
        self.f = None
        dest = folder / "states.h5"
        require(not dest.exists(), "refusing to overwrite state trace")
        os.replace(self.partial, dest)
        meta["states"] = dict(file=dest.name, sha256=sha(dest), count=self.count,
                              model_sha256=self.model_hash, format=STATE_FORMAT)
        return meta

    def close(self):
        # Manager or policy exception. Keep the last coherent interval, never
        # fabricate a terminal verdict or advertise this as a completed rollout.
        partial = False
        try:
            if (self.f is not None and self.public.f and self.public.on_demand and
                    self.count > 1 and self.public.samples == self.count - 1):
                self.public.push(self.boundary)
            if self.f is not None and self.public.f and self.public.samples == self.count:
                self.flush()
                self.public.flush()
                self.f["partial_requests"] = dumps(self.calls)
                data = self.public.data
                if "query_tick" not in data and "image_index" not in data:
                    ticks = [x["tick"] for x in self.calls if x["tick"] < self.count-1]
                    data["query_tick"] = np.asarray(ticks, dtype="<i8")
                    data["image_index"] = np.asarray(self.public.image_index, dtype="<i8")
                    partial = self.count > 1
        finally:
            if self.f is not None:
                self.f.close()
                self.f = None
            self.public.close()
        if partial:
            save(self.root/"partial.json", dict(states=sha(self.partial), observations=sha(self.public.work),
                                               count=self.count, cameras=list(self.protocol.cameras)))


def attach(stream, fn, skills, port, args):
    if not getattr(args, "capture_states", False):
        return stream, fn, skills
    log = PhysicalStream(stream, policy_interface(port, args).cameras, args.video_renderer)
    if stream.on_demand:
        return log, fn, skills  # The demand harness records actual key accesses.
    return (log, InputBoundary(fn, log, "policy"),
            {name: InputBoundary(p, log, name) for name, p in (skills or {}).items()})
