"""Install and launch the native Linux ARM64 CPU camera worker, without sudo."""
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tarfile
import tempfile
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parents[1]
ARM = ROOT / 'engine/optics/arm'
CONFIG = ARM / 'runtime.json'
OIDN = 'openimagedenoise-2.4.1-h2543447_1.conda'
SHA = '0c99f28d41be9f526dbafd9e6cee5d2c0dac87160d46e5e7c02ab44e160629db'
URL = 'https://conda.anaconda.org/conda-forge/linux-aarch64/' + OIDN
LIBS = {'lib/libOpenImageDenoise' + x + '.so.2.4.1'
        for x in ('', '_core', '_device_cpu')}


def configure():
    blender = os.environ.get('MILLI_BLENDER') or shutil.which('blender')
    if blender:
        return dict(exe=str(Path(blender).resolve(strict=True)))
    # The Ubuntu helper uses authenticated APT metadata and a private prefix.
    prefix = ARM / 'ubuntu'
    subprocess.run(['/usr/bin/python3', str(ROOT / 'tools/ubuntu_blender.py'), str(prefix)],
                   check=True)
    return dict(exe=str(prefix / 'usr/bin/blender'), prefix=str(prefix / 'usr'))


def environment(cfg):
    env = dict(os.environ, CUDA_VISIBLE_DEVICES='', OMP_NUM_THREADS='1',
               PYTHONNOUSERSITE='1', OPENBLAS_NUM_THREADS='1', PYTHONUNBUFFERED='1')
    for k in ('PYTHONPATH', 'PYTHONHOME', 'VIRTUAL_ENV', 'BLENDER_SYSTEM_PYTHON',
              'BLENDER_SYSTEM_SCRIPTS', 'BLENDER_SYSTEM_DATAFILES'):
        env.pop(k, None)
    if 'prefix' in cfg:
        root = Path(cfg['prefix'])
        lib = root / 'lib/aarch64-linux-gnu'
        paths = [lib, root / 'lib', lib / 'lapack', lib / 'blas', lib / 'openblas-pthread']
        env['LD_LIBRARY_PATH'] = os.pathsep.join(map(str, paths))
        env['BLENDER_SYSTEM_SCRIPTS'] = str(root / 'share/blender/scripts')
        env['BLENDER_SYSTEM_DATAFILES'] = str(root / 'share/blender/datafiles')
    return env


def command(cfg, threads=1):
    return [cfg['exe'], '--background', '--factory-startup', '--disable-autoexec',
            '-noaudio', '-t', str(threads), '--python-exit-code', '2']


def worker(cfg, args, threads=1):
    entry = ROOT / 'tools/blender_entry.py'
    return command(cfg, threads) + ['--python', str(entry), '--', cfg['site'], *args]


def worker_threads(args):
    """Read the same job as the Cycles script before Blender starts its thread pool."""
    argv = args[1:] if args[:1] == ['-u'] else args
    if len(argv) < 2:
        return 1
    folder = Path(argv[1])
    for name in ('scene.json', 'config.json'):
        path = folder / name
        if path.is_file():
            threads = json.loads(path.read_bytes()).get('threads', 1)
            if type(threads) is not int or not 1 <= threads <= 64:
                raise ValueError('Camera threads must be an integer in [1, 64]')
            return threads
    return 1


def unpack_oidn():
    # Only copy the three regular CPU libraries. No package installation hooks.
    cache = Path(os.environ.get('MILLI_OIDN_ARCHIVE', ARM / OIDN)).resolve()
    if not cache.is_file():
        if 'MILLI_OIDN_ARCHIVE' in os.environ:
            raise SystemExit(f'Missing local OIDN archive: {cache}')
        print('Downloading verified Open Image Denoise CPU library', flush=True)
        with tempfile.TemporaryDirectory(dir=ARM) as tmp:
            f = Path(tmp) / OIDN
            with urllib.request.urlopen(URL, timeout=90) as src, f.open('wb') as dst:
                shutil.copyfileobj(src, dst)
            if hashlib.sha256(f.read_bytes()).hexdigest() != SHA:
                raise ValueError('Downloaded OIDN archive hash mismatch.')
            f.replace(cache)
    if hashlib.sha256(cache.read_bytes()).hexdigest() != SHA:
        raise ValueError('Local OIDN archive hash mismatch.')
    import zstandard
    with zipfile.ZipFile(cache) as archive:
        payload, = [x for x in archive.namelist() if x.startswith('pkg-') and x.endswith('.tar.zst')]
        saved = set()
        with archive.open(payload) as src, zstandard.ZstdDecompressor().stream_reader(src) as r:
            with tarfile.open(fileobj=r, mode='r|') as tar:
                for item in tar:
                    if item.name in LIBS and item.isfile():
                        dest = ARM / item.name
                        dest.parent.mkdir(exist_ok=True)
                        with tar.extractfile(item) as f, dest.with_suffix('.tmp').open('wb') as out:
                            shutil.copyfileobj(f, out)
                        dest.with_suffix('.tmp').replace(dest)
                        saved.add(item.name)
        if saved != LIBS:
            raise RuntimeError('Incomplete Linux ARM64 OIDN archive.')


def install():
    ARM.mkdir(parents=True, exist_ok=True)
    cfg = configure()
    probe = ("import sys,bpy;"
             "print('MILLI_BLENDER',*bpy.app.version[:2],*sys.version_info[:2],"
             "int(bpy.app.build_options.cycles))")
    out = subprocess.check_output(command(cfg) + ['--python-expr', probe],
                                  env=environment(cfg), text=True)
    result, = [line.split()[1:] for line in out.splitlines() if line.startswith('MILLI_BLENDER ')]
    major, minor, py, pv, cycles = result
    if major != '4' or (py, pv) not in [('3', '11'), ('3', '12')] or cycles != '1':
        raise SystemExit('Use Blender 4.x with Cycles and CPython 3.11 or 3.12. See docs/platforms.md.')
    version = py + '.' + pv
    print('Blender', major + '.' + minor, 'Python', version, flush=True)
    flags = ['--only-binary=:all:', '--no-deps', '--upgrade']
    install_cmd = ['uv', 'pip', 'install'] if shutil.which('uv') else [sys.executable, '-m', 'pip', 'install']
    site = ARM / ('modules-' + version)
    subprocess.run(install_cmd + flags + ['--python-version', version, '--target', str(site),
                                         'numpy==1.26.4', 'pillow==13.0.0'], check=True)
    deps = ARM / 'unpack'
    subprocess.run(install_cmd + flags + ['--target', str(deps), '--python-version', '3.10',
                                         'zstandard==0.25.0'], check=True)
    sys.path.insert(0, str(deps))
    unpack_oidn()
    cfg['site'] = str(site)
    subprocess.run(worker(cfg, ['--check']), check=True, env=environment(cfg))
    CONFIG.write_text(json.dumps(cfg, indent=2) + '\n', encoding='utf-8')
    exe = ARM / 'camera'
    exe.write_text('#!/usr/bin/env bash\nset -eu\n'
                   'root=$(cd "$(dirname "$0")/../../.." && pwd -P)\n'
                   'exec "$root/.venv/bin/python" -IB "$root/tools/arm_camera.py" --run "$@"\n',
                   encoding='utf-8')
    exe.chmod(0o755)


if __name__ == '__main__':
    if sys.platform != 'linux' or platform.machine() not in ('aarch64', 'arm64'):
        raise SystemExit('This helper is for Linux ARM64 only.')
    if sys.argv[1:2] == ['--run']:
        cfg = json.loads(CONFIG.read_bytes())
        args = sys.argv[2:]
        threads = worker_threads(args)
        sys.path.insert(0, str(ROOT / 'engine'))
        from render_cpu import bind_renderer
        bind_renderer(threads)
        os.execve(cfg['exe'], worker(cfg, args, threads), environment(cfg))
    install()
