"""Native library names and the separate Blender interpreter for this OS."""
import os
from pathlib import Path

LIB_SUFFIX = '.dll' if os.name == 'nt' else '.so'
RGB_PYTHON = Path(__file__).resolve().parent / 'optics/cpu' / (
    'Scripts/python.exe' if os.name == 'nt' else 'bin/python'
)


def native_name(stem):
    return stem + LIB_SUFFIX
