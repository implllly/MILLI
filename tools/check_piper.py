"""Check the PiPER calibration contract without collecting RGB or taking a step."""
import json

import numpy as np

from milli_sim import ROOT, session


def main():
    config = json.loads((ROOT / 'link/example.json').read_bytes())
    with session() as cell:
        from precisionbench.evaluation import describe
        from milli_link.contract import match, public, signature
        from toolspace.contact import registered_vertices, surfaces

        case = cell.index()['usb_c/common/00/piper']
        env = case.open(observation='rgb_proprio', command='joint', hz=50,
                        language='zh', maximum_chunk=12, width=320, samples=4,
                        stride=2, render_threads=1, horizon=2)
        try:
            port = public(describe(env, case))
            print('PiPER calibration:', signature(port)['calibration_sha256'], flush=True)
            match(port, config)
        finally:
            env.close()

        meshes = surfaces('piper')
        if len(meshes) != 12:
            raise ValueError('Unexpected number of fingertip meshes.')
        for mesh in meshes:
            # One floating-point increment is benign. One micrometre is not.
            tiny = np.nextafter(mesh.local, np.inf)
            np.testing.assert_array_equal(registered_vertices(mesh.label, tiny), mesh.local)
            for invalid in (0.001, float('nan')):
                changed = mesh.local.copy()
                changed[0, 0] += invalid
                try:
                    registered_vertices(mesh.label, changed)
                except ValueError:
                    continue
                raise ValueError('Unexpected acceptance of a modified mesh: ' + mesh.label)
    print('PiPER model matches. All 12 hulls reject a 1 um edit and nonfinite coordinates.')


if __name__ == '__main__':
    main()
