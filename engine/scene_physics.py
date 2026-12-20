"""Bind calibrated external forces to namespaced MJCF instances after every edit."""
import ctypes
from pathlib import Path

import mujoco as mj
import numpy as np

from .runtime_paths import native_name


class _Names:
    """Resolve local part names only during construction of a native force model."""

    def __init__(self, model, *parts):
        self.model = model
        self.prefixes = [part.name + "/" for part in parts]

    def __getattr__(self, attr):
        if attr not in ("body", "joint", "geom"):
            return getattr(self.model, attr)

        def resolve(name):
            for prefix in self.prefixes:
                try:
                    return getattr(self.model, attr)(prefix + name)
                except KeyError:
                    continue
            raise KeyError(name)
        return resolve


class _Ring:
    """Reuse the closed-rod kernel without the scored station's fixed DOF indices."""

    def __init__(self, model, part):
        from .pistongland.compound import Rubber

        rubber = Rubber()
        self.params = rubber.params
        self.n = n = rubber.n
        local = _Names(model, part)
        joints = [local.joint(f"rub{i}") for i in range(n)]
        self.q = int(joints[0].qposadr[0])
        self.v = int(joints[0].dofadr[0])
        # Validate every block before passing array pointers to the native kernel.
        for i, joint in enumerate(joints):
            if (joint.type[0] != mj.mjtJoint.mjJNT_FREE or
                    joint.qposadr[0] != self.q + 7*i or joint.dofadr[0] != self.v + 6*i):
                raise ValueError("invalid seal material coordinates")
        self.geoms = [[local.geom(f"cord{i}" + suffix).id for suffix in ("", "s1", "s2")]
                      for i in range(n)]
        self.forces = np.empty(6*n)
        self.summary = np.empty(15)
        self.edge = np.empty(n)
        self.radii = np.empty(n)
        lib = Path(__file__).parent / "experiments/pistongland" / native_name("test_rod")
        self.predict = ctypes.CDLL(str(lib)).predict
        self.predict.argtypes = [ctypes.c_int] + [ctypes.c_void_p]*7
        self.predict.restype = ctypes.c_int

    def apply(self, model, data):
        arrays = (self.params, data.qpos[self.q:], data.qvel[self.v:],
                  self.forces, self.summary, self.edge, self.radii)
        if self.predict(self.n, *(a.ctypes.data for a in arrays)):
            raise FloatingPointError("seal strain guard")
        model.geom_size[self.geoms, 0] = self.radii[:, None]
        data.qfrc_applied[self.v:self.v + 6*self.n] += self.forces


class _Physics:
    def __init__(self, model, items):
        def parts(asset):
            return [item for item in items.values() if item.asset == asset and not item.fixed]

        self.rings = [_Ring(model, item) for item in parts("o_ring")]
        self.magnet = self.buds = None
        if parts("mac_mag_plug") and parts("mac_mag_computer"):
            from .milli_living.magsafe import MagSafe3
            self.magnet = MagSafe3(_Names(model, parts("mac_mag_plug")[0], parts("mac_mag_computer")[0]))
        group = [parts(key) for key in ("earbuds_case", "earbuds_bud_l", "earbuds_bud_r")]
        if all(group):
            from .milli_living.buds_load import ContactDynamics, profile
            self.buds = ContactDynamics(_Names(model, *(p[0] for p in group)), profile())

    def step(self, model, data, nstep):
        if not self.rings and self.buds is None:
            return self.magnet.step(model, data, nstep)
        for _ in range(nstep):
            saved = data.qfrc_applied.copy()
            try:
                for ring in self.rings:
                    ring.apply(model, data)
                if self.buds is not None and self.magnet is None:
                    self.buds.step(model, data, 1, log=False)
                elif self.magnet is not None:
                    if self.buds is not None:
                        mj.mj_forward(model, data)
                        self.buds._loads(model, data)
                    self.magnet.step(model, data, 1)
                else:
                    mj.mj_step(model, data)
            finally:
                data.qfrc_applied[:] = saved


def bind(model, items):
    physics = _Physics(model, items)
    if physics.rings or physics.magnet or physics.buds:
        return physics
    return None
