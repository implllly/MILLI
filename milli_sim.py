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
def environment(key, **settings):
    """Open a registered case and clean up the engine and render workers on exit."""
    with session() as wc:
        case = wc.index()[key]
        if settings.get('observation', 'rgb_proprio').startswith('rgb'):
            if not RGB_PYTHON.is_file():
                raise RuntimeError('Run install.cmd on Windows or bash install.sh on Linux/macOS for camera support.')
        env = case.open(**settings)
        try:
            yield case, env
        finally:
            env.close()
