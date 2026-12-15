"""Read-only CPU Cycles rendering from exactly two robot-mounted cameras."""

from runtime_paths import RGB_PYTHON
import json
import os
from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace
import numpy as np
import mujoco as mj
from PIL import Image
from contactgeo import c_inner
from ethernet.export import extract, matrix
from .build import replace_once
from .scene import flange
from .sensors import built_in


def program():
    """Reuse the original optics, scene finishes, lights and USB asset builders."""
    original = Path('usbbay/render.py').read_text()
    s = replace_once(
        original,
        'folder=Path(sys.argv[1]);',
        """sys.path.insert(0,str(Path.cwd()))
sys.path.insert(0,str(Path.cwd()/'usbbay'))
folder=Path(sys.argv[1]);""",
    )
    s = replace_once(
        s,
        'collect(globals())',
        """collect(globals())
from openports.surface import attach as physical_arm
physical_arm(globals())""",
    )
    return replace_once(
        s,
        "optics.clip_start=6. if x['camera']=='head' else (5. if x['camera']=='wrist_cam'else 1.)",
        "optics.clip_start=10. if x['camera']=='hand_camera' else (6. if x['camera']=='head' else (5. if x['camera']=='wrist_cam'else 1.))",
    )


class Optics:
    def __init__(self, v, width, samples, threads):
        self.v = v
        self.width = width
        self.temp = tempfile.TemporaryDirectory(prefix='open-ports-')
        self.dd = Path(self.temp.name)
        self.views = {k: built_in(v, k) for k in v.cameras}
        self.order = 0
        self.d = mj.MjData(v.m)
        c = v.c
        sh = extract(SimpleNamespace(m=v.m, c=SimpleNamespace(k=v.arm)), self.dd)
        moving = [g for g in sh if g['type'] == 'open']
        assert len(moving) == int(np.sum(v.m.geom_group == 2))
        spec = dict(
            task={'c': 'typec', 'a': 'typea'}[c.item],
            C=c.origin.tolist(),
            A=np.deg2rad(c.angle),
            P=c.world(c.source()).tolist(),
            points=c.cord + 1,
            scene='usb',
            shapes=[],
            items={},
            variation=0,
            dim=False,
            width=width,
            spp=samples,
            threads=threads,
            light=0.92,
            warm=0.018,
            moving_links=moving,
            carrier=v.arm,
            flange=flange(v.arm),
        )
        if getattr(c, 'shield', None) == 'formed4':
            spec['inner'] = c_inner(v.m)
        self.names = sorted({g['body'] for g in moving} | {g['part'] for g in spec.get('inner', [])})
        (self.dd / 'scene.json').write_text(json.dumps(spec))
        source = self.dd / 'worker.py'
        source.write_text(program())
        env = dict(os.environ, CUDA_VISIBLE_DEVICES='', PYTHONNOUSERSITE='1', OMP_NUM_THREADS='1')
        self.proc = subprocess.Popen(
            [str(RGB_PYTHON), '-u', str(source), str(self.dd)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            env=env,
        )
        try:
            self.read('READY')
        except Exception:
            self.close()
            raise

    def read(self, kind):
        log = []
        token = 'PRECISIONCELL ' + kind + ' '
        for line in self.proc.stdout:
            if line.startswith(token):
                return json.loads(line[len(token) :])
            log = (log + [line])[-20:]
        raise RuntimeError('Blender stopped\n' + ''.join(log))

    def capture(self, name):
        if name not in self.views:
            raise ValueError('this camera does not exist')
        v = self.v
        m, d = v.m, self.d
        assert d is not v.d and d is not v.r.d
        d.qpos[:] = v.d.qpos
        d.qvel[:] = v.d.qvel
        mj.mj_forward(m, d)
        camera = self.views[name]
        cam = d.camera(name)
        parent = m.body(camera.parent).id
        np.testing.assert_allclose(
            d.xpos[parent] + d.xmat[parent].reshape(3, 3) @ camera.position_m,
            cam.xpos,
            rtol=0.0,
            atol=1.0e-10,
        )
        mats = {n: matrix(d.body(n).xpos, d.body(n).xmat) for n in self.names}
        mats['cable'] = matrix(d.body('plug').xpos, d.body('plug').xmat)
        wire = [d.body(f'usbcord{i}').xpos.copy() for i in range(v.c.cord)] + [
            d.site('tail').xpos.copy()
        ]
        request = dict(
            camera=name,
            K=camera.K,
            reference=camera.reference,
            mount=matrix(cam.xpos, cam.xmat),
            transforms=mats,
            tether=(np.array(wire) * 1.0e3).tolist(),
            seq=self.order,
        )
        self.proc.stdin.write(json.dumps(request) + '\n')
        self.proc.stdin.flush()
        r = self.read('FRAME')
        if r['seq'] != self.order or r['projection'] >= 0.004:
            raise ArithmeticError('camera reprojection')
        self.order += 1
        self.last = dict(r, mount=request['mount'], name=name, parent=camera.parent)
        with Image.open(self.dd / 'output.png') as image:
            if image.mode != 'RGBA' or image.getchannel('A').getextrema() != (255, 255):
                raise ValueError('opaque render required')
            arr = np.asarray(image.convert('RGB')).copy()
            assert arr.shape == camera.shape(self.width)
            return arr

    def close(self):
        try:
            if self.proc.poll() is None:
                self.proc.stdin.write('quit\n')
                self.proc.stdin.flush()
                self.proc.wait(timeout=90)
        finally:
            self.temp.cleanup()
