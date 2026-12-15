"""Build the 28 native CPU observers from the same sources as build_cpu.sh.

The PyPI Windows wheel supplies mujoco.dll plus headers. It does not ship
an MSVC import library. Generate just the imports used by these observers.
All paths in the portable build manifest are relative to the engine.
"""

import argparse
import ctypes
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import mujoco as mj

HERE = Path(__file__).resolve().parent
MJ = Path(mj.__file__).resolve().parent
MANIFEST = HERE / 'native-windows.json'
IMPORTS = """mj_comPos mj_contactForce mj_fwdPosition mj_geomDistance mj_kinematics
mj_local2Global mj_objectVelocity mj_step mj_version mju_add3 mju_copy mju_dist3
mju_mulMatTVec mju_mulMatTVec3 mju_scl3 mju_sub3""".split()


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def inputs():
    """Pin all native sources and all generators, including include-only files."""
    files = [Path(__file__).resolve().relative_to(HERE)]
    files += list(map(Path, ['openports/build.py', 'precisionheader/build.py',
                             'pistongland/compile_curved.py', 'runtime_paths.py']))
    for pattern in ('*/*.c', '*/*.cpp', '*/*.h', '*/*.hpp'):
        files.extend(Path('.').glob(pattern))
    return {p.as_posix(): sha(p) for p in sorted(files)}


def targets():
    # source name, output DLL path, exported symbol(s), special flags
    specs = []

    def job(src, dst, names, *opts):
        specs.append((Path(src), Path(dst + '.dll'), names.split(), tuple(opts)))

    job('ethernet/scope.c', 'experiments/rj45/scope', 'sweep')
    job('usbbay/meter.c', 'experiments/usbbay/meter', 'stroke')
    job('usbbay/contact_log.c', 'experiments/usbbay/log', 'measure')
    job('usbbay/witness.c', 'experiments/usbbay/witness', 'witness')
    job('usbbay/witness.c', 'experiments/usbbay/formed', 'formed_witness', '/DFORMED')
    job('throughhole/measure.c', 'experiments/tht/observer', 'trace')
    job('fastener/measure.cpp', 'experiments/fastener/measure', 'observe_key')
    job('precision/sensors.c', 'results/native/sensors', 'sensor_header sensor_version monitor')
    for site in ('flexlock', 'edgekey', 'railmount', 'springwire', 'spindlering'):
        probe = 'sense' if site in ('spindlering', 'springwire') else 'watch'
        job(f'{site}/{probe}.c', f'experiments/{site}/{probe}',
            'witness' if site == 'flexlock' else 'collect')
        job(f'{site}/monitor.c', f'experiments/{site}/monitor', 'tracked')
    job('curved.cpp', 'experiments/pistongland/curved', 'simulate')
    job('opticalseat/flexmeter.c', 'experiments/opticalseat/spring', 'padstep')
    for site, fn in [('wirepath', 'run_wire'), ('microstage', 'run_stage'), ('datumplate', 'run_gauge')]:
        job(f'{site}/monitor.cpp', f'experiments/{site}/monitor', fn)
    job('workpose/clearance.cpp', 'workpose/clearance', 'sweep')
    job('ports.c', 'openports/native/meter', 'witness')
    job('ports.c', 'openports/native/shell', 'formed_witness', '/DFORMED')
    job('range.cpp', 'openports/native/range', 'sweep')
    job('readout.c', 'precisionheader/native/readout', 'trace')
    assert len(specs) == len({dst for _, dst, _, _ in specs}) == 28
    return specs


def generated(out):
    from openports.build import generated as usb
    from precisionheader.build import generated as header
    from pistongland.compile_curved import generated as curved

    _, _, _, meter, sweep = usb()
    _, readout = header()
    for name, text in [('ports.c', meter), ('range.cpp', sweep), ('readout.c', readout),
                       ('curved.cpp', curved())]:
        (out / name).write_text(text, encoding='utf-8', newline='\n')
    # Single defined use in the frozen rod kernel: the input is a nonzero power of two.
    (out / 'bit_scan.h').write_text(
        '#include <intrin.h>\nstatic inline int milli_ctz(unsigned int x) {\n'
        '  unsigned long i; _BitScanForward(&i, x); return (int)i;\n}\n'
        '#define __builtin_ctz milli_ctz\n', encoding='ascii')


def msvc_env():
    if (os.environ.get('VSCMD_ARG_TGT_ARCH', '').lower() == 'x64'
            and shutil.which('cl.exe') and shutil.which('lib.exe')):
        return dict(os.environ)
    vswhere = Path(os.environ['ProgramFiles(x86)']) / 'Microsoft Visual Studio/Installer/vswhere.exe'
    msg = ('Build requires VS 2022 or newer, Desktop development with C++, x64 tools and a '
           'Windows SDK. Alternatively, extract the MILLI Windows ZIP with prebuilt DLLs.')
    if not vswhere.is_file():
        raise SystemExit(msg)
    where = subprocess.check_output([str(vswhere), '-latest', '-products', '*', '-requires',
                                     'Microsoft.VisualStudio.Component.VC.Tools.x86.x64',
                                     '-property', 'installationPath', '-utf8']).decode('utf-8-sig').strip()
    setup = Path(where) / 'VC/Auxiliary/Build/vcvars64.bat'
    if not where or not setup.is_file():
        raise SystemExit(msg)
    cmd = Path(os.environ['SystemRoot']) / 'System32/cmd.exe'
    raw = subprocess.check_output([str(cmd), '/d', '/u', '/c', 'call', str(setup), '>nul', '&&', 'set'])
    env = {}
    for line in raw.decode('utf-16-le').splitlines():
        key, sep, value = line.partition('=')
        if key and sep:
            env[key.upper()] = value
    for tool in ('cl.exe', 'lib.exe', 'link.exe'):
        if not shutil.which(tool, path=env.get('PATH', '')):
            raise SystemExit(msg)
    return env


def compile_all(tmp):
    env = msvc_env()
    # Compile in a temporary directory. Never leave compiler objects in the asset tree.
    def run(tool, *argv):
        exe = shutil.which(tool, path=env['PATH'])
        subprocess.run([exe, '/nologo', *map(str, argv)], check=True, cwd=tmp, env=env)

    generated(tmp)
    inc = next(p for p in (MJ / 'include', MJ / 'include/mujoco')
               if (p / 'mujoco/mujoco.h').is_file())
    lib = ctypes.CDLL(str(MJ / 'mujoco.dll'))
    for name in IMPORTS:
        getattr(lib, name)
    (tmp / 'mujoco.def').write_text(
        'LIBRARY mujoco.dll\nEXPORTS\n' + '\n'.join(IMPORTS) + '\n', encoding='ascii')
    run('lib.exe', '/machine:x64', '/def:mujoco.def', '/out:mujoco.lib')
    for i, (src, dst, symbols, opts) in enumerate(targets(), 1):
        print(f'[{i}/28] {dst.as_posix()}', flush=True)
        src = (HERE if src.parent != Path('.') else tmp) / src
        flags = ['/TP', '/std:c++17', '/EHsc'] if src.suffix == '.cpp' else [
            '/TC', '/std:c11', '/D_Thread_local=__declspec(thread)']
        if src.name == 'curved.cpp':
            flags += ['/FIbit_scan.h']
        run('cl.exe', '/LD', '/O2', '/MD', '/fp:precise', '/utf-8', '/W3', '/WX',
            '/I' + str(inc), '/I' + str(HERE / 'pistongland'), *flags,
            *opts, src, '/link', 'mujoco.lib', '/machine:x64', '/incremental:no',
            '/Brepro', f'/out:{i}.dll', *('/export:' + s for s in symbols))
    for i, (_, dst, _, _) in enumerate(targets(), 1):
        dst.parent.mkdir(parents=True, exist_ok=True)
        (tmp / f'{i}.dll').replace(dst)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rebuild', action='store_true')
    args = parser.parse_args()
    if sys.platform != 'win32' or ctypes.sizeof(ctypes.c_void_p) != 8:
        raise SystemExit('Run this build in native Windows x64 Python.')
    os.chdir(HERE)
    if mj.__version__ != '3.16.0':
        raise SystemExit('Use the pinned MuJoCo build. Run install.cmd.')
    meta = dict(abi='win_amd64', mujoco=mj.__version__,
                mujoco_dll=sha(MJ / 'mujoco.dll'), sources=inputs())
    if args.rebuild or not MANIFEST.exists():
        # Keep temp files on the destination drive for atomic Windows replacement.
        with tempfile.TemporaryDirectory(prefix='.msvc-', dir=HERE) as tmp:
            compile_all(Path(tmp))
        meta['files'] = {dst.as_posix(): sha(dst) for _, dst, _, _ in targets()}
        temp = MANIFEST.with_suffix('.tmp')
        temp.write_text(json.dumps(meta, sort_keys=True, indent=2) + '\n', encoding='utf-8', newline='\n')
        temp.replace(MANIFEST)
    else:
        saved = json.loads(MANIFEST.read_bytes())
        if any(not dst.is_file() for _, dst, _, _ in targets()):
            raise SystemExit('Missing DLL. Re-extract the Windows release or run install.cmd --rebuild.')
        meta['files'] = {dst.as_posix(): sha(dst) for _, dst, _, _ in targets()}
        if meta != saved:
            raise SystemExit('DLL, source or MuJoCo hash mismatch. Use a clean release or install.cmd --rebuild.')
    for _, dst, symbols, _ in targets():
        library = ctypes.CDLL(str(dst.resolve()))
        for name in symbols:
            getattr(library, name)
        if dst.name == 'sensors.dll':
            if library.sensor_header() != library.sensor_version() or library.sensor_header() != mj.mj_version():
                raise SystemExit('MuJoCo library and headers do not match.')
    print('28 Windows DLLs loaded. MuJoCo ABI and exported symbols verified.')


if __name__ == '__main__':
    main()
