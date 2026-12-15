"""Adapt only the model shape guard of the common USB contact observer."""

from pathlib import Path
import tempfile
import ctypes
import subprocess
import hashlib
import json

import mujoco

HERE = Path(__file__).resolve().parent
LIB = HERE / 'native'


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def replace_once(text, anchor, replacement):
    if text.count(anchor) != 1:
        raise ValueError('changed native template')
    return text.replace(anchor, replacement)


def generated():
    """Use the same guarded USB-C and USB-A sources for both compilers."""
    observer = Path('usbbay/witness.c')
    before = observer.read_text()
    after = replace_once(
        before,
        """m->nu!=16||m->neq||n<1||
     plug<16||plug+7>m->nq||back>=m->nq""",
        """(m->nu!=7 && m->nu!=8)||m->neq!=1||n<1||
     m->eq_type[0]!=mjEQ_JOINT||
     !((m->eq_obj1id[0]==m->nu-1 && m->eq_obj2id[0]==m->nu)||
       (m->eq_obj2id[0]==m->nu-1 && m->eq_obj1id[0]==m->nu))||
     plug<m->nu+1||plug+7>m->nq||back>=m->nq||back<0""",
    )
    core = ' for(int t=0;t<n;t++){'
    if before[before.index(core) :] != after[after.index(core) :]:
        raise ValueError('the measurement loop changed')
    guard = Path('workpose/clearance.cpp')
    dist = '#include <climits>\n' + replace_once(
        guard.read_text(), 'm->nq!=16', 'm->nq<9||m->nq>INT_MAX'
    )
    dist = replace_once(dist, 'q+=16', 'q+=m->nq')
    dist = replace_once(dist, 'd->qpos,q,16', 'd->qpos,q,static_cast<int>(m->nq)')

    return observer, guard, core, after, dist


def build():
    LIB.mkdir(exist_ok=True)
    mj = Path(mujoco.__file__).resolve().parent
    (so,) = mj.glob('libmujoco.so.*')
    observer, guard, core, after, dist = generated()

    def compile_one(source, name, symbol, flags):
        lang = 'g++' if source.suffix == '.cpp' else 'gcc'
        dest = source.with_name(name + '.so')
        subprocess.run(
            [
                lang,
                '-Wall',
                '-Wextra',
                '-O3',
                '-Werror',
                '-fPIC',
                '-shared',
                *flags,
                '-I' + str(mj / 'include'),
                str(source),
                '-Wl,-rpath,' + str(mj),
                str(so),
                '-o',
                str(dest),
            ],
            check=True,
        )
        getattr(ctypes.CDLL(str(dest)), symbol)
        dest.replace(LIB / dest.name)

    with tempfile.TemporaryDirectory(dir=LIB) as temp:
        path = Path(temp)
        obs = path / 'meter.c'
        sweep = path / 'range.cpp'
        obs.write_text(after)
        sweep.write_text(dist)
        compile_one(obs, 'meter', 'witness', [])
        compile_one(obs, 'shell', 'formed_witness', ['-DFORMED'])
        compile_one(sweep, 'range', 'sweep', ['-std=c++17'])
        lineage = dict(
            mujoco=mujoco.__version__,
            templates={str(p): digest(p) for p in [observer, guard]},
            built={p.name: digest(p) for p in [obs, sweep]},
            loop=hashlib.sha256(after[after.index(core) :].encode()).hexdigest(),
        )
        (LIB / 'lineage.json').write_text(json.dumps(lineage, indent=2))
        print('Built USB meters and articulated-arm clearance probe', lineage['loop'][:12])


if __name__ == '__main__':
    build()
