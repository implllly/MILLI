"""Compile an independent six-pin observer without changing the source used in the base set."""

from runtime_paths import native_name
from pathlib import Path
import tempfile
import subprocess
import json
import ctypes as ct
import hashlib

import mujoco as mj
from openports.build import replace_once
from throughhole.audit import Meter as Observer
import numpy as np
from throughhole.audit import lab

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'native'


def digest(text):
    return hashlib.sha256(text.encode()).hexdigest()


def generated():
    original = Path('throughhole/measure.c').read_text()
    # AC-One and the open arms use the same seven-coordinate free header.
    # All other movable coordinates must precede the header, with only the
    # stock finger coupling allowed on a single arm.
    code = replace_once(
        original,
        'm->nq!=23||m->nu!=16||n<1)return -1;',
        """n<1||m->nq<7||m->nq>INT_MAX)return -1;
 const int j0=(int)m->nq-7;
 if(m->njnt<1 || m->jnt_type[m->njnt-1]!=mjJNT_FREE ||
    m->jnt_qposadr[m->njnt-1]!=j0 || j0!=m->njnt-1)return -1;
 if(m->nu==16){if(j0!=16 || m->neq)return -1;}
 else if((m->nu!=8 && m->nu!=9) || j0!=m->nu || m->neq!=1 ||
         m->eq_obj1id[0]!=j0-2 || m->eq_obj2id[0]!=j0-1 ||
         m->eq_type[0]!=mjEQ_JOINT)return -1;""",
    )
    code = replace_once(code, 'd->qpos[16+j]', 'd->qpos[j0+j]')
    assert original.split('    mj_step', 1)[1] == code.split('    mj_step', 1)[1]
    return original, '#include <limits.h>\n' + code


def build():
    original, code = generated()
    p = Path(mj.__file__).resolve().parent
    (lib,) = p.glob('libmujoco.so.*')
    OUT.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=OUT) as path:
        file = Path(path) / 'readout.c'
        so = file.with_suffix('.so')
        file.write_text(code)
        subprocess.run(
            [
                'gcc',
                '-O3',
                '-Wall',
                '-Wextra',
                '-Werror',
                '-shared',
                '-fPIC',
                '-I' + str(p / 'include'),
                str(file),
                str(lib),
                '-Wl,-rpath,' + str(p),
                '-o',
                str(so),
            ],
            check=True,
        )
        getattr(ct.CDLL(str(so)), 'trace')
        so.replace(OUT / 'readout.so')
    proof = dict(
        mujoco=mj.__version__,
        base=digest(original),
        built=digest(code),
        contacts=digest(code.split('    mj_step', 1)[1]),
    )
    (OUT / 'lineage.json').write_text(json.dumps(proof, indent=2))
    print('Header meter', proof)


class Meter(Observer):
    width = 32

    def __init__(self, s):
        self.s = s
        self.labels = np.array(list(map(lab, s.names)), dtype=np.int32)
        assert s.j + 7 == s.m.nq and s.j == s.m.joint('component').qposadr.item()
        assert np.sum(np.isin(self.labels, [10, 11])) == 2
        f = self.fn = ct.CDLL(str(OUT / native_name('readout'))).trace
        f.argtypes = [ct.c_void_p] * 3 + [ct.c_int, ct.c_void_p]
        f.restype = ct.c_int


if __name__ == '__main__':
    build()
