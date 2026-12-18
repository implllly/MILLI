"""Compare compiled Industrial and Everyday arms and check calibrated fingertip meshes."""
import json

import numpy as np

from milli_sim import ROOT, session

def compare(robot, industrial, expected):
    """Compare by joint and body name so a parked side cannot shift the pairing."""
    from engine.milli_robots.rig import chains_for, onboard_for
    from milli_living import task
    from milli_living.roster import compile_rig

    everyday, _, cameras = compile_rig(robot, task("life/lens", robot).scene(0))
    installed = chains_for(industrial, robot)
    assert tuple(chain.side for chain in installed) == expected
    assert industrial.nu == sum(len(chain.joints) for chain in installed)

    def same(kind, name, fields):
        a = getattr(industrial, kind)(name)
        b = getattr(everyday, kind)(name)
        prefix = {"joint": "jnt", "camera": "cam"}.get(kind, kind)
        for field in fields.split():
            key = prefix + "_" + field
            np.testing.assert_array_equal(getattr(industrial, key)[a.id], getattr(everyday, key)[b.id],
                                          err_msg=f"{robot} {name} {field}")

    for chain in installed:
        for key in chain.joints:
            same("joint", key, "type limited range pos axis")
            joint = industrial.joint(key).id
            ref = everyday.joint(key).id
            body = industrial.body(industrial.jnt_bodyid[joint]).name
            assert body == everyday.body(everyday.jnt_bodyid[ref]).name
            same("body", body, "pos quat mass inertia ipos iquat gravcomp")
            for field in ("dof_damping", "dof_armature", "dof_frictionloss"):
                np.testing.assert_equal(getattr(industrial, field)[industrial.jnt_dofadr[joint]],
                                        getattr(everyday, field)[everyday.jnt_dofadr[ref]])
            motor = "target/" + key
            assert industrial.actuator(motor).trnid[0] == joint
            same("actuator", motor, "gear gainprm biasprm forcelimited forcerange ctrllimited ctrlrange")
            # MuJoCo derives inherited ranges from the midpoint and half-width.
            np.testing.assert_allclose(industrial.actuator(motor).ctrlrange, industrial.jnt_range[joint],
                                       rtol=0, atol=1e-15)
        same("site", chain.side + "_tcp", "pos quat")
        same("body", chain.wrist, "pos quat mass inertia ipos iquat gravcomp")
    attached = onboard_for(industrial, robot)
    assert attached.keys == cameras.keys
    for name in cameras.keys:
        same("camera", name, "pos quat fovy")
        assert attached.cameras[name].K640 == cameras.cameras[name].K640


def check_ac():
    from ethernet.cell import Cell, Setup
    from ac_compare.front import setup
    from fastener.sensing import model
    from usbbay.station import Bay

    compare("ac", Cell(Setup()).m, ("right",))
    compare("ac", Cell(setup(Setup(), "left_inline", 0)).m, ("left",))
    compare("ac", Bay().m, ("left", "right"))
    compare("ac", model(0)[0], ("right",))


def main():
    config = json.loads((ROOT / 'link/example.json').read_bytes())
    with session() as cell:
        from precisionbench.evaluation import describe
        from milli_link.contract import match, public, signature
        from toolspace.contact import registered_bounds, registered_hull, surfaces

        check_ac()
        for arm, count in {'piper': 12, 'l5': 8, 'panda': 8}.items():
            case = cell.index()['usb_c/common/00/' + arm]
            env = case.open(observation='rgb_proprio', command='joint', hz=50,
                            language='zh', maximum_chunk=12, width=320, samples=4,
                            stride=2, render_threads=1, horizon=2)
            try:
                compare(arm, env.a.m, ("right",))
                port = public(describe(env, case))
                digest = signature(port)['calibration_sha256']
                print(arm, 'calibration', digest, flush=True)
                if arm == 'piper':
                    example_port = port
                if arm == 'l5':
                    from scipy.spatial.transform import Rotation
                    wrist = env.a.m.camera('wrist')
                    # Independent check of the fixed Menagerie angles in radians.
                    expected_axes = Rotation.from_euler('XYZ', [0, -1.1, -1.5708]).as_matrix()
                    axes = Rotation.from_quat(np.roll(wrist.quat, -1)).as_matrix()
                    np.testing.assert_allclose(axes, expected_axes, rtol=0, atol=2e-15)
                # A real shift of the mounted camera must still change the signature.
                cam = env.a.m.camera('head' if arm == 'panda' else port['cameras'][1])
                before = cam.pos.copy()
                try:
                    cam.pos[0] += 1e-6
                    changed = signature(public(describe(env, case)))['calibration_sha256']
                    if changed == digest:
                        raise ValueError('Accepted changed camera position on ' + arm)
                finally:
                    cam.pos[:] = before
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
        match(example_port, config)
    print('Four robots match across domains. All 28 hulls reject 1 um edits and nonfinite inputs.')


if __name__ == '__main__':
    main()
