"""Public API for a MILLI checkout. Prefer a worker process per running environment."""
from contextlib import contextmanager
from pathlib import Path
import os
import sys

from engine.runtime_paths import RGB_PYTHON

ROOT = Path(__file__).resolve().parent
WORKCELL = ROOT / "engine"


@contextmanager
def session(*, legacy_instruction=False):
    """Expose workcell.index() and workcell.schedule() under a scoped project cwd.

    The environment loads relative MJCF/measurement files. Resolve your own output
    paths before entry. Do not share a process with threads changing cwd or mix
    instruction revisions in one process.
    """
    if not __debug__:
        raise RuntimeError("MILLI needs Python assertions enabled")
    where = Path.cwd()
    paths = sys.path[:]
    try:
        from runner import milli
        sys.path.insert(0, str(ROOT / "runner"))
        sys.path.insert(0, str(ROOT / "link"))
        yield milli.init(WORKCELL, legacy_instruction)
    finally:
        os.chdir(where)
        sys.path[:] = paths


@contextmanager
def environment(key=None, *, number=None, arm=None, on_demand=False, **settings):
    """A task number draws a fresh layout on reset. A full key keeps the frozen case.

    Resolve output paths before entering this context. For random episodes call
    reset() to draw a seed or reset(seed=n) to reproduce it. Read env.manifest
    on the evaluator side only. Fixed and random AC-One visual observations
    include head, left_wrist and right_wrist. Use hand="left" or "right" to
    require a particular single-arm controller. Inspect env.interface().control_hand
    before inference. The action chain is independent of the image keys.
    Everyday keys such as "life/lens" take arm= and expose all mounted cameras.
    For industrial RGB, on_demand=True returns a lazy images mapping. Read
    pixels before reset/close. Use the CLI's --on-demand for audited recordings.
    """
    if type(on_demand) is not bool:
        raise TypeError("on_demand must be a boolean")
    if on_demand and ((isinstance(key, str) and key.startswith("life/")) or
                      settings.get("observation", "rgb_proprio") not in ("rgb", "rgb_proprio")):
        raise ValueError("on_demand requires an industrial RGB observation")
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
