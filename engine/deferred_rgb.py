"""Lazy RGB for one already-reset episode.

Only the evaluator sees the intermediate native observations. Their image slots
keep the native Gym schema valid. Use the loader from observe() for policy,
recording and audit. No renderer is created, closed or shared across episodes.
"""
from copy import copy
from types import SimpleNamespace


# These are the native implementations whose complete render inputs are copied
# below. Refuse unfamiliar sensors instead of accidentally using a later pose.
_GROUPS = {
    "precisionbench.assembly", "precisionbench.pair", "precisionbench.ffc",
    "precisionbench.fasten", "precisionbench.clearance",
    "openports.bay", "precisionheader.bay", "milli_living.env",
}


class _Exposure:
    def __init__(self, tick, images=None, render=None):
        self.tick = tick
        self.images = images
        self.render = render

    def load(self):
        if self.images is None:
            self.images = self.render()
            self.render = None
        # Match precisionbench.core.snapshot: callers cannot poison the cache.
        result = {name: rgb.copy() for name, rgb in self.images.items()}
        for rgb in result.values():
            rgb.setflags(write=False)
        return result


class DeferredRGB:
    """Attach between reset and the first step. Call observe on every tick."""

    def __init__(self, env):
        inner = getattr(env, "native", None) or env
        native = self._native = getattr(inner, "unwrapped", inner)
        method = "_rgb" if hasattr(native, "_rgb") else "_capture"
        module = getattr(getattr(native, method, None), "__module__", "")
        allowed = {"precisionbench.ethernet"} if method == "_rgb" else _GROUPS
        if module not in allowed or not native.protocol.has_rgb:
            raise ValueError("deferred RGB requires a registered RGB sensor")
        if native.idx != 0 or not native.cache:
            raise RuntimeError("attach deferred RGB immediately after reset")
        if method in vars(native) or "render" in vars(native):
            raise RuntimeError("camera already has an instance adapter")

        # Keep the original bound implementation on a shallow copy. Its render
        # buffers, worker and scene directory remain owned by the environment.
        self._camera = copy(native)
        self._method = method
        self._frame = _Exposure(0, images=native.cache)
        self._last_tick = -1
        setattr(native, method, self._schedule)
        native.render = self._render_first

    def _schedule(self, name=None):
        """Called by the native stride gate, before the usual timestamp update."""
        native = self._native
        if native.idx != self._frame.tick and hasattr(native, "freeze_exposure"):
            self._frame = _Exposure(native.idx, render=native.freeze_exposure())
        elif native.idx != self._frame.tick:
            camera = copy(self._camera)
            if self._method == "_rgb":
                # Frame.capture uses only qpos and its own private MjData.
                camera.s = SimpleNamespace(d=SimpleNamespace(qpos=native.s.d.qpos.copy()))
            else:
                d = native.a.d
                camera.a = copy(native.a)
                camera.a.d = SimpleNamespace(qpos=d.qpos.copy(), qvel=d.qvel.copy(),
                                             ctrl=d.ctrl.copy(), time=d.time)
            self._frame = _Exposure(native.idx, render=lambda: self._capture(camera))
        # Native validation and snapshot() still run, including all proprioception.
        return native.cache if name is None else native.cache[name]

    def _capture(self, camera):
        if self._method == "_rgb":
            images = {k: camera._rgb(k) for k in camera.protocol.cameras}
            self._native.exposures += len(images)
        elif getattr(camera.eye, "v", None) is self._native.a:
            # Port and Header optics take their source through eye.v. Redirect
            # only the renderer's input, never a field of the live simulator.
            eye = camera.eye
            original, eye.v = eye.v, camera.a
            try:
                images = camera._capture()
            finally:
                eye.v = original
        else:
            images = camera._capture()
        if not camera.observation_space["images"].contains(images):
            raise RuntimeError("invalid deferred RGB exposure")
        return images

    def _render_first(self):
        return self._frame.load()[self._native.protocol.cameras[0]].copy()

    def observe(self, tick, obs):
        """Return (source tick, native exposure timestamp, cached RGB loader)."""
        if self._method is None or tick != self._last_tick + 1 or tick != self._native.idx:
            raise RuntimeError("observe each tick once, starting with reset")
        logical = tick - int(self._native.fault == "unreachable_pose")
        if self._frame.tick != logical - logical % self._native.protocol.stride:
            raise RuntimeError("native exposure schedule changed")
        self._last_tick = tick
        return self._frame.tick, obs["exposure_s"].copy(), self._frame.load

    def close(self):
        """Detach before closing or resetting the environment. Never flush RGB."""
        if self._method is not None:
            delattr(self._native, self._method)
            del self._native.render
            self._method = None
