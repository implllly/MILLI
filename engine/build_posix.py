"""Build the 28 observer libraries on macOS or Linux ARM64.

The API loads ".so" files via ctypes on both systems. On macOS those files
are Mach-O dynamic libraries, built for the current Python process.
"""
import ctypes
import os
from pathlib import Path
import platform
import subprocess
import sys
import tempfile

import mujoco as mj
from native_sources import generated, targets

HERE = Path(__file__).resolve().parent
DARWIN = sys.platform == 'darwin'
MJP = Path(mj.__file__).resolve().parent


def build(out):
    generated(out)
    libs = list(MJP.glob('libmujoco.*.dylib' if DARWIN else 'libmujoco.so.*'))
    if len(libs) != 1 or not (MJP / 'include/mujoco/mujoco.h').is_file():
        raise RuntimeError(f'Expected one MuJoCo library and its C headers in {MJP}')
    if mj.__version__ != '3.16.0':
        raise RuntimeError('Use the pinned MuJoCo build. Run bash install.sh.')
    host = platform.machine()
    flags = ['-O3', '-fPIC', '-Wall', '-Wextra', '-I' + str(MJP / 'include'),
             '-I' + str(HERE / 'pistongland')]
    if DARWIN:
        flags += ['-dynamiclib', '-arch', host]
    else:
        flags += ['-shared']
    specs = targets('.so')
    staged = []
    for index, (src, dst, symbols, definitions) in enumerate(specs, 1):
        print(f'[{index}/{len(specs)}] {dst.as_posix()}', flush=True)
        source = (HERE if src.parent != Path('.') else out) / src
        tmp = out / f'{index}.so'
        cmd = ([os.getenv('CXX') or 'c++', '-std=c++17'] if src.suffix == '.cpp'
               else [os.getenv('CC') or 'cc', '-std=gnu11'])
        if src.name == 'sensors.c':
            cmd.append('-ffp-contract=off')
        if DARWIN:
            cmd.extend(['-Xlinker', '-install_name', '-Xlinker', '@rpath/' + dst.name])
        subprocess.run([*cmd, *flags, *('-D' + d for d in definitions), str(source),
                        '-Xlinker', '-rpath', '-Xlinker', str(MJP), str(libs[0]), '-lm',
                        '-o', str(tmp)], check=True)
        handle = ctypes.CDLL(str(tmp))
        for symbol in symbols:
            getattr(handle, symbol)
        if dst.name == 'sensors.so':
            if not handle.sensor_header() == handle.sensor_version() == mj.mj_version():
                raise RuntimeError('MuJoCo header and runtime versions differ.')
        staged.append((tmp, dst))
    # A failed compilation leaves the previous working set in place.
    for tmp, dst in staged:
        dst.parent.mkdir(parents=True, exist_ok=True)
        tmp.replace(dst)
    print(f'{len(staged)} native libraries loaded on {platform.system()} {host}. '
          'MuJoCo ABI and exported symbols verified.')


if __name__ == '__main__':
    os.chdir(HERE)
    with tempfile.TemporaryDirectory(prefix='.cpu-', dir=HERE) as tmp:
        build(Path(tmp))
