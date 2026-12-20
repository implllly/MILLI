"""Public single- and dual-arm interaction boundary for MILLI Everyday."""
from copy import deepcopy
from dataclasses import asdict
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np
from engine.milli_robots import motion, signals
from engine.milli_robots.signals import plain

from milli_layouts.sampling import check_seed, fresh_seed
from . import VERSION
from .collision import CollisionMonitor
from .mesh_audit import audit_meshes
from .roster import compile_rig, DT


def physics_id(m):
    """Hash the physical drawing and state layout, without machine-specific file paths."""
    h = sha256(VERSION.encode("ascii") + m.names)
    for k in ("body_pos body_quat body_mass body_inertia body_ipos body_iquat body_parentid "
              "jnt_type jnt_axis jnt_pos jnt_range jnt_stiffness qpos0 qpos_spring dof_damping "
              "dof_frictionloss dof_armature geom_contype geom_conaffinity geom_type geom_size "
              "exclude_signature pair_geom1 pair_geom2 geom_bodyid geom_group "
              "geom_pos geom_quat geom_friction geom_solref geom_solimp geom_dataid mesh_vert "
              "mesh_face actuator_trnid actuator_gear actuator_gainprm actuator_biasprm "
              "actuator_ctrllimited actuator_ctrlrange actuator_forcelimited actuator_forcerange "
              "jnt_actfrclimited jnt_actfrcrange tendon_stiffness "
              "wrap_prm site_pos site_quat cam_pos cam_quat cam_fovy").split():
        a = np.ascontiguousarray(getattr(m, k))
        h.update(str((k, a.shape, a.dtype.str)).encode("ascii"))
        h.update(a.tobytes())
    if m.npair:
        for key in ("pair_dim", "pair_solref", "pair_solreffriction", "pair_solimp",
                    "pair_friction", "pair_margin", "pair_gap", "pair_adhesion"):
            h.update(np.ascontiguousarray(getattr(m, key)).tobytes())
    for k in ("timestep", "integrator", "cone", "solver", "iterations", "gravity",
              "ccd_tolerance", "ccd_iterations", "disableflags"):
        h.update(np.asarray(getattr(m.opt, k)).tobytes())
    return h.hexdigest()


class Everyday:
    """A fresh physical layout for every reset. Evaluator state never enters a camera packet."""
    def __init__(self, case, protocol, contact_profile=None):
        self.contact_profile = deepcopy(contact_profile)
        self.task = case
        self.protocol = protocol
        self.manifest = None
        self.renderer = None
        self._closed = self._pending = self._done = False

    def prepare(self, seed=None):
        if self._closed:
            raise RuntimeError("closed environment")
        previous = self.manifest and self.manifest["seed"]
        seed = fresh_seed(previous) if seed is None else check_seed(seed)
        self._release()
        self.manifest = None
        self._pending = self._done = False
        self.scene = (self.task.scene(seed) if self.contact_profile is None else
                      self.task.scene(seed, self.contact_profile))
        m, chains, self.rig = compile_rig(self.task.arm, self.scene)
        if self.rig.keys != self.task.cameras or m.opt.timestep != DT:
            raise RuntimeError("inconsistent platform contract")
        self.m, self.d = m, mj.MjData(m)
        self.arms = tuple(motion.Arm(m, t) for t in chains)
        d = self.d
        if hasattr(self.scene, "initial"):
            self.scene.initial(m, d)
        motion.standby(m, d, self.task.arm, self.arms, balcony=self.scene.category == "yellow_leaf")
        self.scene.bind(m, d, self.arms)
        self.magnet = getattr(self.scene, "magnet", None)
        self.physics = getattr(self.scene, "physics", None)
        if self.physics is not None:
            self.physics.step(m, d, 200, log=False)
        elif self.magnet is not None:
            self.magnet.step(m, d, round(self.scene.settle_seconds/DT))
        else:
            mj.mj_step(m, d, round(getattr(self.scene, "settle_seconds", 0.1)/DT))
        mj.mj_forward(m, d)
        self._validate()
        self.ticks = 0
        self.fault = ""
        self.collision = CollisionMonitor(m, d, self.arms, getattr(self.scene, "on_contact", None))
        if self.magnet is not None:
            self.magnet.intermediate = self.collision.intermediate
        self.collision.boundary(m, d)
        self._metrics = self.scene.measure(m, d, 0.)
        self._states, self._actions = [d.qpos.copy()], []
        # Slow policies must not create long blind intervals. Keep actual
        # solver states on a clock that also includes all command endpoints.
        hz = self.protocol.hz
        self._mesh_hz = {5: 50, 10: 50, 20: 100, 25: 50, 40: 80}.get(hz, hz)
        self._mesh_frames = self._states if self._mesh_hz == hz else [self._states[0]]
        self._mesh_result = None
        self._mesh_failed = False
        self._bounds = signals.bounds(self.arms, self.protocol.command)
        self._exposure, self.cache = None, {}
        self.manifest = plain(dict(sampler=VERSION, seed=seed, task=self.task.task,
                                   arm=self.task.arm, posture="home", start=self.task.start,
                                   placement=self.scene.layout, model_sha=physics_id(m)))
        if self.physics is not None:
            from .buds_load import checksum
            self.manifest["model_sha"] = checksum([self.manifest["model_sha"],
                                                    self.scene.revision, self.physics.cfg])
        elif self.magnet is not None:
            from .buds_load import checksum
            self.manifest["magnetic_field"] = self.magnet.profile.copy()
            self.manifest["model_sha"] = checksum([self.manifest["model_sha"], self.magnet.profile])
        self._pending = True
        return seed

    def _validate(self):
        if (self.d.warning.number.any() or not np.isfinite(self.d.qpos).all()
                or not np.isfinite(self.d.qvel).all() or not np.isfinite(self.d.ctrl).all()):
            raise FloatingPointError("unstable simulation")

    def _require(self, reset=False):
        if self._closed:
            raise RuntimeError("closed environment")
        if reset and (self.manifest is None or self._pending):
            raise RuntimeError("call reset() first")
        if self.manifest is None:
            self.prepare()

    @property
    def action_space(self):
        self._require()
        return self._bounds

    @property
    def control_hand(self):
        return self.interface().control_hand

    @property
    def observation_space(self):
        self._require()
        proto = self.protocol
        return signals.observation_space(self._signals(), proto)

    def _signals(self):
        proto, d = self.protocol, self.d
        obs = {"instruction": self.scene.instruction[int(proto.language == "en")],
               "time_s": np.array([self.ticks/proto.hz])}
        if proto.observation != "rgb":
            obs.update(signals.vector_obs(self.arms, d))
        if proto.observation == "state":
            # Explicit privileged track. Include the actual stationary fixture poses.
            obs.update(qpos=d.qpos.copy(), qvel=d.qvel.copy(),
                       body_xyz=d.xpos.copy(), body_xyzw=np.roll(d.xquat, -1, axis=-1))
        return obs

    @property
    def idx(self):
        # Count all submitted actions. A rejected pose has no physical duration.
        return len(self._actions)

    def _capture(self):
        return self.renderer.observe(self.d, self.rig)

    def freeze_exposure(self):
        """Keep only the transforms consumed by the mounted cameras and renderer."""
        from types import SimpleNamespace
        data = SimpleNamespace(**{k: getattr(self.d, k).copy()
                                  for k in ("xpos", "xquat", "cam_xpos", "cam_xmat")})
        renderer, rig = self.renderer, self.rig
        return lambda: renderer.observe(data, rig)

    def _observe(self):
        obs, proto = self._signals(), self.protocol
        if proto.has_rgb:
            if self.renderer is None:
                from .render import Renderer
                self.renderer = Renderer(self.m, self.task.arm, self.scene,
                                         proto.width, proto.samples, proto.render_threads)
            if self.idx % proto.stride == 0 and not self.fault:
                self.cache = self._capture()
                self._exposure = self.ticks/proto.hz
            obs["exposure_s"] = np.array([self._exposure])
            obs["images"] = {k: v.copy() for k, v in self.cache.items()}
        return obs

    def reset(self, *, seed=None, options=None):
        if options:
            raise ValueError("per-episode overrides disabled")
        if seed is not None:
            seed = check_seed(seed)
        if not self._pending or (seed is not None and seed != self.manifest["seed"]):
            self.prepare(seed)
        obs = self._observe()
        self._pending = False
        return obs, {}

    def _substep(self, m, d):
        self.collision.substep(m, d)
        if self.collision.steps % round(1 / (DT * self._mesh_hz)) == 0:
            self._mesh_frames.append(d.qpos.copy())

    def _mesh_report(self):
        if self._mesh_result is None:
            self._mesh_result = audit_meshes(
                self.m, self.scene, self.arms, self._mesh_frames, self._mesh_hz
            )
            self._mesh_failed = not self._mesh_result["valid"]
        return self._mesh_result

    def step(self, action):
        self._require(reset=True)
        if self._done:
            raise RuntimeError("episode has ended")
        u = np.asarray(action, dtype=np.float64)
        proto = self.protocol
        try:
            commands = motion.commands(self.arms, self.d.ctrl, u, self._bounds, proto.command)
        except motion.ReachError:
            self.fault = "unreachable_pose"
            self._metrics = dict(self._metrics, success=False)
        else:
            sampled = getattr(self.scene, "control_sampled", False)
            self._metrics = motion.advance(
                self.m, self.d, self.arms, commands, round(1./(proto.hz*DT)),
                observe=None if sampled else self.scene.measure,
                physics=self.magnet if self.magnet is not None else self.physics,
                on_contact=(self.collision.substep if self._mesh_frames is self._states
                            else self._substep))
            if sampled:
                self._metrics = self.scene.measure(self.m, self.d, 1./proto.hz)
            self._validate()
            self.ticks += 1
            self.collision.boundary(self.m, self.d)
        self._states.append(self.d.qpos.copy())
        self._mesh_result = None
        self._actions.append(u.copy())
        success = bool(self._metrics["success"]) and self.collision.valid
        if success:
            success = not self._mesh_failed and self._mesh_report()["valid"]
        terminated = success or bool(self.fault)
        timeout = self.ticks >= proto.horizon and not terminated
        self._done = terminated or timeout
        return self._observe(), float(success)-float(bool(self.fault)), terminated, timeout, {}

    def report(self):
        self._require(reset=True)
        completed = bool(self._metrics["success"])
        geometry = self.collision.report()
        mesh = geometry["mesh"] = self._mesh_report()
        if not mesh["valid"] and geometry["valid"]:
            geometry["valid"] = False
            geometry["first_violation"] = dict(mesh["violation"], reason="visual_intersection")
        success = completed and geometry["valid"]
        return plain(dict(self._metrics, task_complete=completed, geometry=geometry,
                          dwell_basis="functional",
                          success=success, strict=success, fault=self.fault,
                          elapsed_s=self.ticks/self.protocol.hz, dt=DT,
                          ticks=self.ticks*round(1./(self.protocol.hz*DT))))

    def specification(self):
        self._require()
        return dict(version=VERSION, task=self.task.task, arm=self.task.arm,
                    protocol=asdict(self.protocol), random_layout=deepcopy(self.manifest),
                    simulator="mujoco-"+mj.__version__)

    def interface(self):
        self._require()
        return signals.interface(self.task.task, self.task.arm, self.protocol, self._bounds, self.arms, self.rig)

    def forward(self, q, side=None):
        """TCP position and rotation matrix in the policy frame for one arm."""
        self._require()
        return motion.forward(self.arms, q, side)

    def render(self):
        """Return the most recent policy exposure without advancing its clock."""
        self._require(reset=True)
        if not self.cache:
            raise RuntimeError("RGB disabled")
        return self.cache[self.protocol.cameras[0]].copy()

    def contact_trace(self):
        """Evaluator-only substep loads. No inferred contact in RGB observations."""
        self._require(reset=True)
        p = self.physics
        if p is None or not self._actions:
            raise ValueError("no contact trace recorded")
        from .buds_load import checksum
        values = np.stack(p.logs) if p.logs else np.empty((0, len(p.head)))
        if (len(values) != self.ticks*round(1./(self.protocol.hz*DT))
                or not np.isfinite(values).all()):
            raise FloatingPointError("incomplete or non-finite contact trace")
        return dict(samples=values, columns=np.asarray(p.head), hz=np.asarray(round(1./DT)),
                    model_sha=np.asarray(self.manifest["model_sha"]),
                    profile_sha=np.asarray(checksum(p.cfg)))

    def save_trace(self, path):
        """Write evaluator-side states for the offline player. Never a policy observation."""
        self._require(reset=True)
        if not self._actions:
            raise ValueError("no action to replay")
        extra = {}
        if self.physics is not None:
            import json
            extra["contact_profile"] = json.dumps(self.physics.cfg, allow_nan=False, sort_keys=True)
        with Path(path).open("xb") as f:
            np.savez_compressed(f, task=self.task.task, robot=self.task.arm,
                                model_sha=self.manifest["model_sha"], seed=self.manifest["seed"],
                                qpos=np.stack(self._states), actions=np.stack(self._actions),
                                time=np.minimum(np.arange(len(self._states)), self.ticks)/self.protocol.hz,
                                fault=self.fault,
                                version=VERSION, command=self.protocol.command, hz=self.protocol.hz, **extra)

    def _release(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def close(self):
        self._release()
        self._closed = True
