"""Isolated CPU rendering. Six bore radii, supply orientation and all robot poses come from the same model."""

from runtime_paths import RGB_PYTHON
from dataclasses import asdict
import json
import os
import hashlib
import subprocess
import tempfile
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import mujoco as mj
from PIL import Image
from ethernet.export import extract, matrix
from openports.build import replace_once
from openports.optical import Optics as Reader, program
from openports.scene import flange
from openports.sensors import built_in as camera


def board_assets(folder, diameter):
    """Edit only the six selected 64-vertex rings. Preserve PCB artwork registration and all other bores."""
    data = Path('experiments/tht')
    d = json.loads((data / 'board.json').read_text())
    with np.load(data / 'surface.npz', allow_pickle=False) as f:
        src = {k: f[k] for k in f.files}
    v = src['verts'].copy()
    selected = np.flatnonzero(src['ids'] == 'ICSP')
    targets = [x for x in d['drills'] if x['name'] == 'ICSP']
    assert len(selected) == len(targets) == 6
    changed = np.zeros(len(v), bool)
    for pos, i in zip(targets, selected):
        span = slice(int(src['ends'][i - 1]), int(src['ends'][i]))
        ring = v[span]
        centre = np.array(pos['xy'])
        assert len(ring) == 64 and pos['hole'] == 0.95 and pos['shape'] == 'octagon'
        np.testing.assert_allclose(ring.mean(0), centre, rtol=0, atol=1e-10)
        step = np.linalg.norm(ring - centre, axis=1)
        np.testing.assert_allclose(step, 0.475, rtol=0, atol=1e-10)
        ring[:] = centre + (ring - centre) * diameter / pos['hole']
        pos['hole'] = diameter
        np.testing.assert_allclose(
            np.linalg.norm(ring - centre, axis=1), diameter * 0.5, rtol=0, atol=1.0e-10
        )
        changed[span] = True

    assert changed.sum() == 384 and np.array_equal(v[~changed], src['verts'][~changed])
    from .surface import surface

    src['verts'], src['tris'], src['ends'], topology = surface(v, src['ends'])
    v = src['verts']
    np.savez(folder / 'surface.npz', **src)
    (folder / 'board.json').write_text(json.dumps(d))
    for n in ('coat1.png', 'coat16.png', 'relief1.png', 'relief16.png'):
        # Ordinary Windows accounts do not need symlink privileges.
        texture = (data / n).resolve(strict=True)
        if os.name == 'nt':
            import shutil
            shutil.copyfile(texture, folder / n)
        else:
            (folder / n).symlink_to(texture)
    return dict(
        diameter_mm=diameter,
        movable_vertices=int(changed.sum()),
        topology=topology,
        face_sha256=hashlib.sha256(src['tris'].astype('<u4').tobytes()).hexdigest(),
        triangle_count=len(src['tris']),
        xy_sha256=hashlib.sha256(v.astype('<f8').tobytes()).hexdigest(),
    )


def worker(folder):
    render = replace_once(
        program(),
        'from electronics import collect,flex',
        'sys.path.insert(0,str(folder))\nfrom fitted_board import collect,flex',
    )
    render = replace_once(
        render, 'physical_arm(globals())', "if cfg['carrier']!='ac':physical_arm(globals())"
    )
    cell = replace_once(
        Path('usbbay/electronics.py').read_text(),
        "Q=transform(cfg['P'],(0,0,cfg['A']))",
        "Q=transform(cfg['P'],(0,0,cfg['feed_angle']))",
    )
    cell = replace_once(
        cell, 'from throughhole.appearance import create', 'from fitted_surfaces import create'
    )
    visual = replace_once(
        Path('throughhole/appearance.py').read_text(), "file=Path('experiments/tht')", 'file=folder'
    )
    # Match the facets at all six exits to the 64-sided bores. Leave other components unchanged.
    visual = replace_once(
        visual, 'else tin,ri=r,k=32)', "else tin,ri=r,k=(64 if p['name']=='ICSP' else 32))"
    )
    visual = replace_once(
        visual,
        '    fixture();laminate();components();adapter()',
        '    from precisionheader.worktop import printed\n    printed(globals())\n    fixture();laminate();components();adapter()',
    )
    src = folder / 'worker.py'
    (folder / 'fitted_board.py').write_text(cell)
    (folder / 'fitted_surfaces.py').write_text(visual)
    src.write_text(render)
    return src


class Optics(Reader):
    def __init__(self, v, width, samples, threads):
        self.v = v
        self.width = width
        self.temp = tempfile.TemporaryDirectory(prefix='precision-header-')
        self.dd = Path(self.temp.name)
        self.views = {k: camera(v, k) for k in v.cameras}
        c = v.c
        self.board = board_assets(self.dd, c.diameter)
        self.order = 0
        self.d = mj.MjData(v.m)
        shapes = extract(SimpleNamespace(m=v.m, c=SimpleNamespace(k=v.arm)), self.dd)
        kind = 'robot' if v.dbl else 'open'
        moving = [o for o in shapes if o['type'] == kind]
        assert len(moving) == int(np.sum(v.m.geom_group == 2))
        spec = dict(
            task='icsp',
            C=c.at.tolist(),
            A=np.deg2rad(c.angle),
            P=c.world(c.src).tolist(),
            part=asdict(c),
            feed_angle=np.deg2rad(c.magazine),
            scene='usb',
            shapes=moving if v.dbl else [],
            items={},
            variation=0,
            dim=False,
            width=width,
            spp=samples,
            threads=threads,
            light=0.92,
            warm=0.018,
            moving_links=[] if v.dbl else moving,
            carrier=v.arm,
            # The base renderer always calibrates the right jaw. Register the
            # left jaw maps in the fitted AC-One build as well.
            left_finish='A252b' if v.dbl else None,
            flange=[] if v.dbl else flange(v.arm),
        )
        self.names = sorted({g['body'] for g in moving} | {'header', 'blade0', 'blade1'})
        (self.dd / 'scene.json').write_text(json.dumps(spec, allow_nan=False))
        src = worker(self.dd)
        env = dict(os.environ, CUDA_VISIBLE_DEVICES='', PYTHONNOUSERSITE='1', OMP_NUM_THREADS='1')
        self.proc = subprocess.Popen(
            [str(RGB_PYTHON), '-u', str(src), str(self.dd)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            env=env,
        )
        try:
            self.read('READY')
        except BaseException:
            self.close()
            raise

    def capture(self, name):
        if name not in self.views:
            raise ValueError('No other views are installed')
        v = self.v
        m, d = v.m, self.d
        assert d is not v.d and (v.dbl or d is not v.r.d)
        d.qpos[:] = v.d.qpos
        d.qvel[:] = v.d.qvel
        mj.mj_forward(m, d)
        info = self.views[name]
        cam = d.camera(name)
        i = m.body(info.parent).id
        np.testing.assert_allclose(
            d.xpos[i] + d.xmat[i].reshape(3, 3) @ info.position_m, cam.xpos, atol=1e-10, rtol=0
        )
        tmp = np.empty(9)
        mj.mju_quat2Mat(tmp, np.asarray(info.quat_wxyz, dtype=np.float64))
        np.testing.assert_allclose(
            d.xmat[i].reshape(3, 3) @ tmp.reshape(3, 3), cam.xmat.reshape(3, 3), atol=1e-10, rtol=0
        )
        transforms = {n: matrix(d.body(n).xpos, d.body(n).xmat) for n in self.names}
        request = dict(
            camera=name,
            K=info.K,
            reference=info.reference,
            mount=matrix(cam.xpos, cam.xmat),
            transforms=transforms,
            seq=self.order,
        )
        self.proc.stdin.write(json.dumps(request, allow_nan=False) + '\n')
        self.proc.stdin.flush()
        result = self.read('FRAME')
        if result['seq'] != self.order or result['projection'] >= 0.004:
            raise ArithmeticError('camera projection')
        self.order += 1
        self.last = dict(result, mount=request['mount'], name=name, parent=info.parent, board=self.board)
        with Image.open(self.dd / 'output.png') as image:
            if image.mode != 'RGBA' or image.getchannel('A').getextrema() != (255, 255):
                raise ValueError('opaque image required')
            rgb = np.asarray(image.convert('RGB')).copy()
        assert rgb.shape == info.shape(self.width)
        return rgb
