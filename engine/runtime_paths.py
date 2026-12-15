"""Native library names and the separate Blender interpreter for this OS."""
import os
import platform
import sys
from pathlib import Path

LIB_SUFFIX = '.dll' if os.name == 'nt' else '.so'
RGB_PYTHON = Path(__file__).resolve().parent / 'optics/cpu' / (
    'Scripts/python.exe' if os.name == 'nt' else 'bin/python'
)
if sys.platform == 'linux' and platform.machine() in ('arm64', 'aarch64'):
    RGB_PYTHON = Path(__file__).resolve().parent / 'optics/arm/camera'


def native_name(stem):
    return stem + LIB_SUFFIX
