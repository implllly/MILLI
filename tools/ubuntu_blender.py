"""Extract Blender and missing runtime libraries under the checkout on Ubuntu 24.04.

Uses the local Ubuntu APT index for the dependency graph and SHA-256 hashes.
No apt transaction, package maintainer script or privileged operation is run.
"""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tempfile
import urllib.error
import urllib.request

HINT = ('Use a native Blender 4.x executable with Cycles and Python 3.11/3.12 '
        '(MILLI_BLENDER=/path/to/blender), or use bash install.sh --physics-only.')
DEFAULT = 'https://ports.ubuntu.com/ubuntu-ports'


def packages():
    if (platform.freedesktop_os_release().get('VERSION_ID') != '24.04' or
            platform.freedesktop_os_release().get('ID') != 'ubuntu'):
        raise SystemExit(HINT)
    try:
        import apt
        import apt_pkg
    except ImportError:
        raise SystemExit('Missing system python3-apt. ' + HINT)
    apt_pkg.config.set('APT::Install-Recommends', '0')
    cache = apt.Cache()
    if 'blender' not in cache or not cache['blender'].candidate:
        raise SystemExit('Missing Ubuntu universe index for Blender. ' + HINT)
    # Only change the in-memory resolver. Skip already installed system libraries.
    cache['blender'].mark_install()
    result = []
    for pkg in sorted(cache.get_changes(), key=lambda p: p.name):
        if pkg.is_installed:
            continue
        sources = []
        for v in pkg.versions:
            if not any(a.trusted and a.origin == 'Ubuntu' and a.archive in
                       ('noble', 'noble-updates', 'noble-security') for a in v.origins):
                continue
            if v.architecture not in ('arm64', 'all') or not v.filename.startswith('pool/'):
                continue
            if len(v.sha256 or '') == 64:
                sources.append((v.filename, v.sha256))
        if not sources:
            raise SystemExit('No verified Ubuntu package for ' + pkg.name + '. ' + HINT)
        result.append(sources)
    return result


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def fetch(versions):
    mirror = os.environ.get('MILLI_UBUNTU_MIRROR', DEFAULT).rstrip('/')
    if not mirror.startswith('https://'):
        raise ValueError('MILLI_UBUNTU_MIRROR must use HTTPS.')
    error = None
    for path, digest in versions:
        archive = downloads / Path(path).name
        if archive.is_file() and sha(archive) == digest:
            return archive
        for server in dict.fromkeys([mirror, DEFAULT]):
            try:
                tmp = archive.with_suffix('.part')
                with urllib.request.urlopen(f'{server}/{path}', timeout=75) as r, tmp.open('wb') as f:
                    shutil.copyfileobj(r, f)
                if sha(tmp) != digest:
                    raise ValueError('SHA-256 mismatch for ' + path)
                tmp.replace(archive)
                return archive
            except urllib.error.HTTPError as exc:
                error = exc
                if exc.code == 404:
                    continue
            except (urllib.error.URLError, TimeoutError) as exc:
                error = exc
        # Only try an older indexed version for a removed package, never on hash mismatch.
        if not isinstance(error, urllib.error.HTTPError) or error.code != 404:
            break
    raise RuntimeError(f'Could not fetch {versions[0][0]}. Refresh your Ubuntu indexes. {HINT}') from error


if __name__ == '__main__':
    prefix = Path(sys.argv[1]).absolute()
    prefix.parent.mkdir(parents=True, exist_ok=True)
    downloads = prefix.parent / 'deb-cache'
    downloads.mkdir(exist_ok=True)
    if (prefix / 'usr/bin/blender').is_file() and (prefix / '.milli-runtime').is_file():
        sys.exit(0)
    if prefix.exists() or prefix.is_symlink():
        raise SystemExit('Unexpected local Blender directory. Install in a fresh checkout.')
    plan = packages()
    print(f'Preparing a private Blender runtime from {len(plan)} Ubuntu packages.', flush=True)
    with tempfile.TemporaryDirectory(dir=prefix.parent) as tmp:
        stage = Path(tmp) / 'prefix'
        stage.mkdir()
        with ThreadPoolExecutor(max_workers=3) as pool:
            for i, archive in enumerate(pool.map(fetch, plan), 1):
                subprocess.run(['dpkg-deb', '-x', archive, stage], check=True)
                if i % 20 == 0 or i == len(plan):
                    print(f'Blender runtime {i}/{len(plan)}', flush=True)
        if not (stage / 'usr/bin/blender').is_file():
            raise SystemExit(HINT)
        (stage / '.milli-runtime').write_text('Ubuntu 24.04 Linux ARM64\n')
        stage.replace(prefix)
