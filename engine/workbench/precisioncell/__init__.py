"""PrecisionCell, the live control track of PrecisionBench."""
import os
import sys
from pathlib import Path
if sys.platform.startswith('linux') and 'MUJOCO_GL' not in os.environ:
    os.environ.setdefault('MUJOCO_GL','egl')
    os.environ.setdefault('EGL_PLATFORM','surfaceless')
    os.environ.setdefault('LIBGL_ALWAYS_SOFTWARE','1')
    os.environ.setdefault('LP_NUM_THREADS','1')
    sw='/usr/share/glvnd/egl_vendor.d/50_mesa.json'
    if Path(sw).is_file():os.environ.setdefault('__EGL_VENDOR_LIBRARY_FILENAMES',sw)
from .programs import TASKS,SCENES,SPLITS,suite
__version__="0.2.0"
from .cooperative import DUAL,available as dual_suite
CATALOG={**TASKS,**DUAL}
def list_tasks(split='train'):
    return suite(split)+dual_suite(split)
def make(task='red_to_square',*args,**kwargs):
    if task in DUAL:
        from .cooperative import DualCell
        return DualCell(task,*args,**kwargs)
    from .env import PrecisionCell
    return PrecisionCell(task,*args,**kwargs)
