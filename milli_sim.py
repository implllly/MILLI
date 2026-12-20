"""Public API for a MILLI checkout. Prefer a worker process per running environment."""
from contextlib import contextmanager
from pathlib import Path
import os
import sys

from engine.runtime_paths import RGB_PYTHON
from engine.milli_robots.protocol import INTERFACE_VERSION

ROOT = Path(__file__).resolve().parent
WORKCELL = ROOT / "engine"


def __getattr__(name):
    # Keep registry-only commands usable without importing MuJoCo.
    if name == "Scene":
        from engine.scene import Scene
        return Scene
    if name == "open_task":
        from engine.task_scene import open_task
        return open_task
    raise AttributeError(name)


@contextmanager
def session():
    """Expose workcell.index() and workcell.schedule() under a scoped project cwd.

    The environment loads relative MJCF/measurement files. Resolve your own output
    paths before entry. Do not share a process with threads changing cwd.
    """
    if not __debug__:
        raise RuntimeError("MILLI needs Python assertions enabled")
    where = Path.cwd()
    paths = sys.path[:]
    try:
        from runner import milli
        sys.path.insert(0, str(ROOT / "runner"))
        sys.path.insert(0, str(ROOT / "link"))
        yield milli.init(WORKCELL)
    finally:
        os.chdir(where)
        sys.path[:] = paths


@contextmanager
def environment(key=None, *, task_id=None, robot=None, number=None, arm=None,
                interface=INTERFACE_VERSION, on_demand=False, **settings):
    """Open one registered task with a milli.robot/1 controller.

    Use task_id="rj45" or "lens" and robot="ac" for a fresh layout. Native
    task numbers, life/<slug> and fully specified case keys are also accepted.
    reset(seed=n) binds an episode. interface().active_sides gives the action
    order, independently of the mounted cameras. forward(q, side) returns the
    registered TCP in the arm base. Keep manifest on the evaluator side.
    With on_demand=True, access lazy RGB images before reset or close.
    """
    if interface != INTERFACE_VERSION:
        raise ValueError("expected milli.robot/1")
    if robot is not None:
        if arm is not None:
            raise ValueError("supply one robot")
        arm = robot
    if task_id is not None:
        if key is not None or number is not None:
            raise ValueError("supply one task identifier")
        from milli_eval.protocol_v2 import catalog
        if not isinstance(task_id, str) or task_id not in catalog():
            raise ValueError(f"unknown task {task_id!r}")
        key = catalog()[task_id]["native_id"]
    if type(on_demand) is not bool:
        raise TypeError("on_demand must be a boolean")
    if on_demand and settings.get("observation", "rgb_proprio") not in ("rgb", "rgb_proprio"):
        raise ValueError("on_demand requires an RGB observation")
    with session() as wc:
        if isinstance(key, str) and key.startswith("life/"):
            if number is not None:
                raise ValueError("an Everyday key already specifies the task")
            from milli_living import task
            case = task(key, "ac" if arm is None else arm)
        elif isinstance(key, str):
            if number is not None or arm is not None:
                raise ValueError("a registered key already specifies the task and robot")
            case = wc.index()[key]
        else:
            from milli_layouts import task
            if number is not None and key is not None:
                raise ValueError("supply one task number")
            case = task(number if key is None else key, "ac" if arm is None else arm)
        if settings.get('observation', 'rgb_proprio').startswith('rgb'):
            if not RGB_PYTHON.is_file():
                raise RuntimeError('Run install.cmd on Windows or bash install.sh on Linux/macOS for camera support.')
        env = case.open(**settings)
        try:
            if on_demand:
                from demand import Episode
                env = Episode(env)
            yield case, env
        finally:
            env.close()
