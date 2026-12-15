"""Keep bundled mesh names independent of the Windows installation path."""
import os
from pathlib import Path


def model_path(path):
    """MuJoCo on Windows opens mesh files through narrow filenames.

    The runner enters the engine directory before reading bundled assets.
    Keep that prefix out of MJCF, even for folders containing non-ASCII text.
    Leave other installations and external asset locations unchanged.
    """
    if os.name == "nt":
        try:
            return Path(path).resolve().relative_to(Path.cwd()).as_posix()
        except ValueError:
            pass
    return str(path)
