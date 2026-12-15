"""Entry point executed by Blender's embedded Python on Linux AArch64."""
import runpy
import sys
from pathlib import Path

# Treat the worker directory exactly as CPython's script mode does. Several
# workcells have a local electronics.py, each with different contact geometry.
args = sys.argv[sys.argv.index('--') + 1:]
site = Path(args.pop(0))
sys.path.insert(0, str(site))
sys._milli_external_oidn = True

if args == ['--check']:
    import bpy
    import numpy as np
    import subprocess
    from PIL import Image
    root = Path(__file__).resolve().parents[1]
    subprocess.run([str(root / '.venv/bin/python'), '-IB',
                    str(root / 'engine/usbbay/steady.py'), '--check'], check=True)
    print('MILLI Cycles CPU with external OIDN 2.4.1 ready', bpy.app.version_string)
else:
    if args[0] == '-u':
        args.pop(0)
    sys.argv = args
    path = Path(args[0]).resolve(strict=True)
    sys.path.insert(0, str(path.parent))
    runpy.run_path(str(path), run_name='__main__')
