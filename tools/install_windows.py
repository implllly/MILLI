"""Build or verify local Windows x64 modules and run the public smoke tests."""

import argparse
import os
from pathlib import Path
import platform
import shutil
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
ENGINE = ROOT / 'engine'
UV = shutil.which('uv.exe')


def run(*parts, cwd=ROOT):
    subprocess.run(list(map(str, parts)), cwd=cwd, check=True)


def install(env, version, requirements):
    exe = env / 'Scripts/python.exe'
    if not exe.is_file():
        if env.exists():
            raise SystemExit(f'{env} exists and is not a Windows virtual environment. Use a clean checkout.')
        env.parent.mkdir(parents=True, exist_ok=True)
        if UV:
            run(UV, 'venv', '--python', version, env)
        else:
            run('py.exe', '-' + version, '-m', 'venv', env)
    run(exe, '-c',
        'import sys,struct;assert sys.version.split()[0].startswith(sys.argv[1]+".") '
        'and struct.calcsize("P")==8, "Unexpected Python version or architecture"', version)
    installer = [UV, 'pip', 'install', '--python', exe] if UV else [exe, '-m', 'pip', 'install']
    run(*installer, '--only-binary=:all:', '-r', ROOT / requirements)
    return exe


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--physics-only', action='store_true', help='skip the separate Blender runtime')
    p.add_argument('--rebuild', action='store_true', help='recompile all DLLs with Visual Studio')
    args = p.parse_args()
    if sys.platform != 'win32' or struct.calcsize('P') != 8 or platform.machine().lower() not in ('amd64', 'x86_64'):
        raise SystemExit('This installer requires 64-bit Windows on x86-64.')
    engine = install(ROOT / '.venv', '3.10', 'requirements.txt')
    if not args.physics_only:
        rgb = install(ENGINE / 'optics/cpu', '3.11', 'requirements-rgb.txt')
        run(rgb, '-c', 'import bpy,OpenEXR;print("Blender",bpy.app.version_string)')
    run(engine, 'build_windows.py', *(['--rebuild'] if args.rebuild else []), cwd=ENGINE)
    os.environ['PYTHONPATH'] = os.pathsep.join(str(ROOT / d) for d in ('.', 'runner', 'link'))
    os.environ['PATH'] = str(engine.parent) + os.pathsep + os.environ['PATH']
    run(engine, ROOT / 'runner/milli.py', 'verify', '--engine')
    run(engine, ROOT / 'tools/windows_cli.py', 'smoke')
    print(r'Ready. Try .\milli.cmd tasks or .\milli.cmd demo runs\first')


if __name__ == '__main__':
    try:
        main()
    except subprocess.CalledProcessError as exc:
        raise SystemExit(exc.returncode)
