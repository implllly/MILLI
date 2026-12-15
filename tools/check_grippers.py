"""Test USB-C model identity and contact geometry. No step or render is required."""
import json

import numpy as np

from milli_sim import ROOT, session

# Unmodified v1.1.0 Linux x86-64 calibration signatures, 320 px at 50 Hz, stride 2.
EXPECTED = {
    'piper': (12, '8913edd045fec6d449b036160a1b4186b1477d0d58bd6627c1688bee17840de8'),
    'l5': (8, '448ef32c7996a16f122289ef0413a49a7c698f2bb4f287f235ac38f39eff25c1'),
    'panda': (8, 'e69679c05226db7bca04cc08033d65c7ee7eebbc520992d5462a3e4a581b5e05'),
}


def main():
    config = json.loads((ROOT / 'link/example.json').read_bytes())
    with session() as cell:
        from precisionbench.evaluation import describe
        from milli_link.contract import match, public, signature
        from toolspace.contact import registered_bounds, registered_hull, surfaces

        for arm, (count, expected) in EXPECTED.items():
            case = cell.index()['usb_c/common/00/' + arm]
            env = case.open(observation='rgb_proprio', command='joint', hz=50,
                            language='zh', maximum_chunk=12, width=320, samples=4,
                            stride=2, render_threads=1, horizon=2)
            try:
                port = public(describe(env, case))
                digest = signature(port)['calibration_sha256']
                print(arm, 'calibration', digest, flush=True)
                if digest != expected:
                    raise ValueError('Calibration mismatch for ' + arm)
                if arm == 'piper':
                    match(port, config)
            finally:
                env.close()

            meshes = surfaces(arm)
            if len(meshes) != count:
                raise ValueError('Unexpected number of fingertip meshes for ' + arm)
            for mesh in meshes:
                bounds = np.asarray(mesh.bounds['aabb'])
                bounds[bounds == 0.0] *= -1
                fixed = registered_bounds(arm, mesh.label, bounds)
                if json.dumps(fixed) != json.dumps(mesh.bounds['aabb']):
                    raise ValueError('Signed zero differs from the registered bounds')
                bounds[0, 0] = np.nextafter(bounds[0, 0], np.inf)
                try:
                    registered_bounds(arm, mesh.label, bounds)
                except ValueError:
                    pass
                else:
                    raise ValueError('Accepted changed bounds: ' + mesh.label)
                bottom = mesh.bounds['lower_pad_mm']
                tiny = np.nextafter(mesh.local, np.inf)
                points, height = registered_hull(arm, mesh.label, tiny, np.nextafter(bottom, np.inf))
                np.testing.assert_array_equal(points, mesh.local)
                np.testing.assert_equal(height, bottom)
                for offset, dz in [(0.001, 0), (0, 0.001), (float('nan'), 0), (0, float('inf'))]:
                    changed = mesh.local.copy()
                    changed[0, 0] += offset
                    try:
                        registered_hull(arm, mesh.label, changed, bottom + dz)
                    except ValueError:
                        continue
                    raise ValueError('Accepted modified contact geometry: ' + mesh.label)
    print('All three signatures match. All 28 hulls reject 1 um edits and nonfinite inputs.')


if __name__ == '__main__':
    main()
