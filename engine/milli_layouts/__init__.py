"""MILLI testing on new physical layouts. Import from inside milli_sim.session()."""
from copy import deepcopy
from dataclasses import dataclass
from numbers import Integral

from engine.milli_robots import resolve
from precisionbench.catalog import BY_NAME
from precisionbench.core import ProtocolSpec
from precisionbench.longform import LongProtocol

from .sampling import MAX_PROPOSALS, VERSION, Draw, Infeasible, NoLayout, check_seed, fresh_seed


@dataclass(frozen=True)
class Task:
    number: int
    task: str
    station: int
    arm: str
    start: str

    def protocol(self, settings, cameras=None):
        vision = settings.get("observation", "rgb_proprio") in ("rgb", "rgb_proprio")
        if cameras is None:
            robot = resolve(self.arm, "industrial", self.number)
            cameras = BY_NAME[self.task].cameras(self.arm) if robot.backend == "archive" else robot.cameras
        cls = LongProtocol if self.station == 4 else ProtocolSpec
        return cls(start=self.start, cameras=tuple(cameras) if vision else (), **settings).validate()

    def open(self, observation="rgb_proprio", command="joint", *, hz=20, horizon=None,
             width=320, samples=4, stride=1, maximum_chunk=12, language="zh", render_threads=2,
             posture=None, views="mounted", hand="auto"):
        from precisionbench.evaluation import seconds

        limit = seconds(self) * hz
        if horizon is None:
            horizon = limit
        elif horizon > limit:
            raise ValueError("horizon exceeds the task budget")
        settings = dict(observation=observation, command=command, hz=hz, horizon=horizon,
                        width=width, samples=samples, stride=stride, maximum_chunk=maximum_chunk,
                        language=language, render_threads=render_threads)
        if command == "policy_local":
            raise ValueError("choose joint, pose_base, delta_base or delta_tool")
        if self.station == 1 and hz > 50:
            raise ValueError("RJ45 accepts at most 50 Hz")
        # The active wrist is chosen by geometry when the device is constructed.
        self.protocol(settings, ("head",))
        if posture is None:
            posture = "handoff" if self.start == "handoff" else "home"
        valid = ("handoff",) if self.start == "handoff" else ("home", "ready")
        if posture not in valid:
            raise ValueError(f"allowed postures for this task: {valid}")
        if views not in ("mounted", "active"):
            raise ValueError("expected mounted or active views")
        robot = resolve(self.arm, "industrial", self.number)
        if robot.backend == "rj45" and (posture != "home" or views != "mounted" or hand != "auto"):
            raise ValueError("shared RJ45 rigs use home, mounted cameras and automatic routing")
        from robot_views import check_hand
        check_hand(hand, self.arm)
        if hand != "auto" and (self.station > 5 or (self.station == 4 and hand != "right")):
            raise ValueError("this task has no matching single-hand action interface")
        return RandomEnv(self, settings, posture, views, hand)


def describe(number, arm="ac"):
    """Station metadata is independent of installed robots and frozen cases."""
    if isinstance(number, bool) or not isinstance(number, Integral) or not 1 <= number <= len(BY_NAME):
        raise ValueError("expected a task number from 1 to 33")
    name = tuple(BY_NAME)[int(number)-1]
    site = BY_NAME[name]
    return Task(int(number), name, site.index, arm, site.role(name))


def task(number, arm="ac"):
    spec = describe(number, arm)
    resolve(arm, "industrial", spec.number)
    return spec


def _build(t, draw, settings, hand='auto'):
    robot = resolve(t.arm, "industrial", t.number)
    if robot.backend == "adapter":
        return robot.adapter().industrial(robot, t, draw, settings, hand=hand)
    if robot.backend == "rj45":
        from .shared_network import build
        return build(robot, t, draw, settings)
    if t.station in (1, 2, 3, 5):
        from .connectors import build
        return build(t, draw, settings, hand=hand)
    elif t.station == 4:
        from .fasteners import build
    else:
        from .fixtures import build
    return build(t, draw, settings)


class RandomEnv:
    """The policy sees an ordinary episode. Only the evaluator sees the draw.

    prepare() is optional. CLI callers use it to bind the active wrist before
    constructing a policy. No command, prefix trajectory or score is run during
    selection. On a failed action the evaluator never requests a second draw.
    """

    def __init__(self, t, settings, posture, views, hand):
        self.hand = hand
        self.views = views
        self.posture = posture
        self.task = t
        self.settings = settings
        self.native = None
        self.manifest = None
        self._pending = None
        self._closed = False

    def _release(self):
        old, self.native = self.native, None
        self._pending = None
        if old is not None:
            old.close()

    def close(self):
        self._release()
        self._closed = True

    def prepare(self, seed=None):
        if self._closed:
            raise RuntimeError("environment closed")
        previous = self.manifest["seed"] if self.manifest is not None else None
        seed = fresh_seed(previous) if seed is None else check_seed(seed)
        self._release()
        self.manifest = None
        reasons = {}
        for attempt in range(MAX_PROPOSALS):
            draw = Draw(self.task.station, seed, attempt)
            candidate = None
            locked = False
            try:
                from .starts import initial_observation
                from .cameras import configure
                from robot_views import check_route

                if self.hand != "auto" and self.task.station != 4:
                    # First bind the same draw as auto, with no image render.
                    # A policy's hand requirement must never cause a redraw.
                    probe, _ = _build(self.task, draw, dict(self.settings, observation="proprio"))
                    try:
                        initial_observation(self.task, probe, seed, self.posture)
                        self._validate(probe)
                    finally:
                        probe.close()
                    locked = True
                candidate, summary = _build(self.task, draw, self.settings, self.hand)
                check_route(candidate, self.hand)
                if not hasattr(candidate, "robot_interface"):
                    configure(self.task, candidate, self.views)
                if hasattr(candidate, "reset_layout"):
                    observation, info = candidate.reset_layout(seed, self.posture)
                else:
                    observation, info = initial_observation(self.task, candidate, seed, self.posture)
                self._validate(candidate)
                self.manifest = dict(sampler=VERSION, seed=seed, attempt=attempt, rejected=reasons,
                                     number=self.task.number, arm=self.task.arm,
                                     start=self.task.start, posture=self.posture, placement=summary)
                self._pending = (observation, info)
                self.native = candidate
                return seed
            except Infeasible as exc:
                if locked:
                    raise ValueError(f"{self.hand} hand unavailable for seed {seed}, proposal "
                                     f"{attempt}. No replacement layout or hand was used.") from exc
                key = str(exc)
                reasons[key] = reasons.get(key, 0) + 1
            finally:
                if candidate is not None and candidate is not self.native:
                    candidate.close()
        raise NoLayout(f"task {self.task.number}, {self.task.arm}, seed {seed}: "
                       f"no valid start after {MAX_PROPOSALS} proposals: {reasons}")

    def _validate(self, native):
        import numpy as np
        d = native.a.d
        if not (np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all() and
                np.isfinite(d.ctrl).all()) or d.warning.number.any():
            raise FloatingPointError("nonfinite or unstable reset")
        if self.task.start == "feed" and d.ncon:
            raise Infeasible("initial_contact")

    def reset(self, *, seed=None, options=None):
        if options:
            raise ValueError("per-episode overrides disabled")
        if seed is not None:
            seed = check_seed(seed)
        if self._pending is None or (seed is not None and seed != self.manifest["seed"]):
            self.prepare(seed)
        first, self._pending = self._pending, None
        return first

    def _get(self):
        if self.native is None:
            self.prepare()
        return self.native

    @property
    def control_hand(self):
        from robot_views import control_hand
        native = self._get()
        if hasattr(native, "robot_interface"):
            return native.robot_interface().control_hand
        return control_hand(native)

    @property
    def protocol(self):
        return self._get().protocol

    @property
    def action_space(self):
        return self._get().action_space

    @property
    def observation_space(self):
        return self._get().observation_space

    def step(self, action):
        if self.native is None or self._pending is not None:
            raise RuntimeError("reset before step")
        return self.native.step(action)

    def report(self):
        if self.native is None or self._pending is not None:
            raise RuntimeError("reset before report")
        return self.native.report()

    def specification(self):
        return dict(self._get().specification(), random_layout=deepcopy(self.manifest))

    def interface(self):
        from precisionbench.evaluation import describe
        native = self._get()
        if hasattr(native, "robot_interface"):
            return native.robot_interface()
        return describe(native, self.task)

    def render(self):
        return self._get().render()
