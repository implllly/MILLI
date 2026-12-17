"""Public single- and dual-arm interaction boundary for MILLI Everyday."""
from copy import deepcopy
from dataclasses import asdict
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np
from gymnasium import spaces
from scipy.spatial.transform import Rotation

from milli_layouts.sampling import check_seed, fresh_seed
from precisionbench.evaluation import Interface
from . import VERSION
from .motion import Arm, advance, standby
from .roster import compile_rig, DT


def physics_id(m):
    """Hash the physical drawing and state layout, without machine-specific file paths."""
    h = sha256(VERSION.encode("ascii") + m.names)
    for k in ("body_pos body_quat body_mass body_inertia body_ipos body_iquat body_parentid "
              "jnt_type jnt_axis jnt_pos jnt_range jnt_stiffness qpos0 qpos_spring dof_damping "
              "dof_frictionloss dof_armature geom_contype geom_conaffinity geom_type geom_size "
              "geom_pos geom_quat geom_friction geom_solref geom_solimp geom_dataid mesh_vert "
              "mesh_face actuator_gainprm actuator_biasprm actuator_ctrlrange tendon_stiffness "
              "wrap_prm site_pos site_quat cam_pos cam_quat cam_fovy").split():
        a = np.ascontiguousarray(getattr(m, k))
        h.update(str((k, a.shape, a.dtype.str)).encode("ascii"))
        h.update(a.tobytes())
    for k in ("timestep", "integrator", "cone", "solver", "iterations", "gravity"):
        h.update(np.asarray(getattr(m.opt, k)).tobytes())
    return h.hexdigest()


def bounds(arms, mode):
    pairs = []
    for a in arms:
        if mode == "joint":
            lo, hi = a.low, a.high
        elif mode == "pose_base":
            hi = np.array([1.4]*3+[1.]*4)
            lo = -hi
        else:
            hi = np.array([.015]*3+[.14]*3)
            lo = -hi
        pairs.append((np.r_[lo, 0.], np.r_[hi, a.chain.gap_max]))
    lo, hi = (np.concatenate(v) for v in zip(*pairs))
    return spaces.Box(lo, hi, dtype=np.float64)


def sensors(model, rig, protocol):
    if not protocol.has_rgb:
        return {}
    scale = protocol.width/640
    details = {}
    for name, view in rig.cameras.items():
        v = view.camera_id
        fx, fy, cx, cy = view.K640
        details[name] = dict(
            mount=view.parent, source=view.calibration,
            size_wh=(protocol.width, protocol.width*3//4),
            fx_fy_cx_cy=(fx*scale, fy*scale, (cx+.5)*scale-.5, (cy+.5)*scale-.5),
            xyz_m=model.cam_pos[v].tolist(),
            xyzw=np.roll(model.cam_quat[v], -1).tolist(),
            axes="camera to mount, +X right, +Y up, -Z forward")
    return details


def vector_obs(arms, d):
    state = {k: [] for k in ("q", "dq", "gripper", "finger_q", "tcp", "target_q", "target_gripper")}
    for a in arms:
        q = d.qpos[a.qpos]
        u = d.ctrl[a.act]
        p, R = a.pose(d)
        state["q"].extend(q[:-2])
        state["dq"].extend(d.qvel[a.dofs[:-2]])
        state["gripper"].append(a.chain.measure(q[-2:]))
        state["finger_q"].extend(q[-2:])
        state["target_q"].extend(u[:-2])
        state["target_gripper"].append(a.chain.measure(u[-2:]))
        state["tcp"].extend(np.r_[p, Rotation.from_matrix(R).as_quat()])
    return {k: np.asarray(v, dtype=np.float64) for k, v in state.items()}


def plain(value):
    if isinstance(value, dict):
        return {k: plain(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [plain(v) for v in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    return value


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
        self.arms = tuple(Arm(m, t) for t in chains)
        d = self.d
        if hasattr(self.scene, "initial"):
            self.scene.initial(m, d)
        standby(m, d, self.task.arm, self.arms, balcony=self.scene.category == "yellow_leaf")
        self.scene.bind(m, d, self.arms)
        self.physics = getattr(self.scene, "physics", None)
        if self.physics is not None:
            self.physics.step(m, d, 200, log=False)
        else:
            mj.mj_step(m, d, round(getattr(self.scene, "settle_seconds", 0.1)/DT))
        mj.mj_forward(m, d)
        self._validate()
        self.ticks = 0
        self._metrics = self.scene.measure(m, d, 0.)
        self._states, self._actions = [d.qpos.copy()], []
        self._bounds = bounds(self.arms, self.protocol.command)
        self._exposure, self._frames = None, {}
        self.manifest = plain(dict(sampler=VERSION, seed=seed, task=self.task.task,
                                   arm=self.task.arm, posture="home", start=self.task.start,
                                   placement=self.scene.layout, model_sha=physics_id(m)))
        if self.physics is not None:
            from .buds_load import checksum
            self.manifest["model_sha"] = checksum([self.manifest["model_sha"],
                                                    self.scene.revision, self.physics.cfg])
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
    def observation_space(self):
        self._require()
        proto = self.protocol
        entries = {}
        for key, v in self._signals().items():
            if key == "instruction":
                entries[key] = spaces.Text(max_length=max(1, len(v)), charset=set(v))
            else:
                entries[key] = spaces.Box(-np.inf, np.inf, v.shape, dtype=np.float64)
        if proto.has_rgb:
            w = proto.width
            entries["images"] = spaces.Dict([
                (k, spaces.Box(0, 255, (w*3//4, w, 3), dtype=np.uint8)) for k in self.rig.keys])
            entries["exposure_s"] = spaces.Box(0., np.inf, (1,), dtype=np.float64)
        return spaces.Dict(entries)

    def _signals(self):
        proto, d = self.protocol, self.d
        obs = {"instruction": self.scene.instruction[int(proto.language == "en")],
               "time_s": np.array([self.ticks/proto.hz])}
        if proto.observation != "rgb":
            obs.update(vector_obs(self.arms, d))
        if proto.observation == "state":
            # Explicit privileged track. Include the actual stationary fixture poses.
            obs.update(qpos=d.qpos.copy(), qvel=d.qvel.copy(),
                       body_xyz=d.xpos.copy(), body_xyzw=np.roll(d.xquat, -1, axis=-1))
        return obs

    def _observe(self):
        obs, proto = self._signals(), self.protocol
        if proto.has_rgb:
            if self.renderer is None:
                from .render import Renderer
                self.renderer = Renderer(self.m, self.task.arm, self.scene,
                                         proto.width, proto.samples, proto.render_threads)
            if self.ticks % proto.stride == 0:
                self._frames = self.renderer.observe(self.d, self.rig)
                self._exposure = self.ticks/proto.hz
            obs["exposure_s"] = np.array([self._exposure])
            obs["images"] = {k: v.copy() for k, v in self._frames.items()}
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

    def step(self, action):
        self._require(reset=True)
        if self._done:
            raise RuntimeError("episode has ended")
        u = np.asarray(action, dtype=np.float64)
        if not self._bounds.contains(u) or not np.isfinite(u).all():
            raise ValueError("invalid action shape or bounds")
        # Solve both targets before mutating either actuator. An invalid pose
        # raises ReachError without advancing simulation time or the other arm.
        proto = self.protocol
        commands = [a.command(self.d, x, proto.command) for a, x in
                    zip(self.arms, np.split(u, len(self.arms)), strict=True)]
        sampled = getattr(self.scene, "control_sampled", False)
        self._metrics = advance(self.m, self.d, self.arms, commands,
                                round(1./(proto.hz*DT)), observe=None if sampled else self.scene.measure,
                                physics=self.physics, on_contact=getattr(self.scene, "on_contact", None))
        if sampled:
            self._metrics = self.scene.measure(self.m, self.d, 1./proto.hz)
        self._validate()
        self.ticks += 1
        self._states.append(self.d.qpos.copy())
        self._actions.append(u.copy())
        success = bool(self._metrics["success"])
        timeout = self.ticks >= proto.horizon and not success
        self._done = success or timeout
        return self._observe(), float(success), success, timeout, {}

    def report(self):
        self._require(reset=True)
        return plain(self._metrics)

    def specification(self):
        self._require()
        return dict(version=VERSION, task=self.task.task, arm=self.task.arm,
                    protocol=asdict(self.protocol), random_layout=deepcopy(self.manifest),
                    simulator="mujoco-"+mj.__version__)

    def interface(self):
        self._require()
        proto, box = self.protocol, self._bounds
        calibration = dict(
            frame="world, x forward, y left, z up, metres, radians, quaternion xyzw",
            sides=[a.side for a in self.arms],
            joints=[a.chain.joints[:-2] for a in self.arms],
            tcp=[self.m.site(a.tcp).name for a in self.arms],
            gap_m=[a.chain.gap_max for a in self.arms],
            cameras=sensors(self.m, self.rig, proto))
        return Interface(self.task.task, self.task.arm, self.task.start, proto.hz,
                         proto.horizon, proto.observation, proto.cameras,
                         proto.command, proto.maximum_chunk,
                         tuple(box.low.tolist()), tuple(box.high.tolist()), calibration,
                         'both' if len(self.arms) == 2 else 'single')

    def contact_trace(self):
        """Evaluator-only substep loads. No inferred contact in RGB observations."""
        self._require(reset=True)
        p = self.physics
        if p is None or not p.logs:
            raise ValueError("no contact trace recorded")
        from .buds_load import checksum
        values = np.stack(p.logs)
        if (len(values) != self.ticks*round(1./(self.protocol.hz*DT))
                or not np.isfinite(values).all()):
            raise FloatingPointError("incomplete or non-finite contact trace")
        return dict(samples=values, columns=np.asarray(p.head), hz=np.asarray(round(1./DT)),
                    model_sha=np.asarray(self.manifest["model_sha"]),
                    profile_sha=np.asarray(checksum(p.cfg)))

    def save_trace(self, path):
        """Write evaluator-side states for the offline player. Never a policy observation."""
        self._require(reset=True)
        if not self.ticks:
            raise ValueError("no action to replay")
        extra = {}
        if self.physics is not None:
            import json
            extra["contact_profile"] = json.dumps(self.physics.cfg, allow_nan=False, sort_keys=True)
        with Path(path).open("xb") as f:
            np.savez_compressed(f, task=self.task.task, robot=self.task.arm,
                                model_sha=self.manifest["model_sha"], seed=self.manifest["seed"],
                                qpos=np.stack(self._states), actions=np.stack(self._actions),
                                time=np.arange(self.ticks+1)/self.protocol.hz,
                                version=VERSION, command=self.protocol.command, hz=self.protocol.hz, **extra)

    def _release(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def close(self):
        self._release()
        self._closed = True
