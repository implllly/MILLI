"""Check the registered robots against their HDF5 snapshots.

Run python -m tools.check_robot_assets --check --render views
or python -m tools.check_robot_assets ac panda --report checks.json.
"""

import argparse
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import h5py
import mujoco as mj
import numpy as np

from engine.milli_robots import available, resolve
from engine.milli_robots import motion, rig


def read(path):
    with h5py.File(path) as f:
        if f.attrs["format"] != "milli-camera-assembly/3":
            raise ValueError("Unknown HDF5 schema")
        if mj.__version__ != f.attrs["mujoco"]:
            raise RuntimeError("Use MuJoCo " + f.attrs["mujoco"])
        buf = f["model"][:].tobytes()
        if hashlib.sha256(buf).hexdigest() != f.attrs["model_sha256"]:
            raise ValueError("Model checksum failed")
        m = mj.MjModel.from_binary_path("robot.mjb", assets={"robot.mjb": buf})
        d = mj.MjData(m)
        mj.mj_setState(m, d, f["state"][0], int(f.attrs["mask"]))
        mj.mj_forward(m, d)
        for name, g in f["cameras"].items():
            assert m.body(m.cam_bodyid[m.camera(name).id]).name == g.attrs["parent"]
    return m, d


def check(robot, path, m, d):
    """Probe every camera contact geom in a separate copy. Sample jaw clearance explicitly, even for pairs filtered by the simulator."""
    baseline = int(d.ncon)
    snapshot, initial = read(path)
    np.testing.assert_allclose(initial.qpos, d.qpos, atol=1e-10)
    for field in (
        "cam_pos",
        "cam_quat",
        "cam_fovy",
        "geom_group",
        "geom_contype",
        "geom_conaffinity",
        "body_mass",
        "body_inertia",
        "jnt_range",
    ):
        np.testing.assert_allclose(
            getattr(m, field), getattr(snapshot, field), atol=1e-10
        )
    del initial, snapshot
    with h5py.File(path) as f:
        cams = {}
        for key, g in f["cameras"].items():
            i = m.cam(key).id
            np.testing.assert_allclose(m.cam_pos[i], g["pos"][:], atol=1e-10)
            np.testing.assert_allclose(m.cam_quat[i], g["quat_wxyz"][:], atol=1e-10)
            np.testing.assert_allclose(m.cam_fovy[i], g["fovy_deg"][()], atol=1e-10)
            v = list(g["visual_geoms"].asstr()[:])
            c = list(g["collision_geoms"].asstr()[:])
            assert v and c and any("housing" in n for n in c)
            for n in v + c:
                j = m.geom(n).id
                assert m.cam_bodyid[i] == m.geom_bodyid[j] and m.geom_group[j] == (
                    2 if n in v else 3
                )
                if n in c:
                    assert m.geom_contype[j] and m.geom_conaffinity[j] & 2
            cams[key] = dict(parent=g.attrs["parent"], visual=v, collisions=c)
        assert len(cams) == m.ncam
        arms = {
            key: (
                dict(a.attrs),
                list(a["pads"].asstr()[:]),
                list(a["joints"].asstr()[-2:]),
            )
            for key, a in f["arms"].items()
        }
        digest = f.attrs["model_sha256"]
    root, assets, _, _ = rig.base(robot)
    b = ET.SubElement(root.find("worldbody"), "body", name="check_object", pos="0 0 5")
    ET.SubElement(b, "freejoint", name="check_object")
    ET.SubElement(
        b,
        "geom",
        name="probe",
        type="sphere",
        size=".002",
        contype="2",
        conaffinity="0",
    )
    mm = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)
    dd = mj.MjData(mm)
    dd.qpos[: m.nq] = d.qpos
    mj.mj_forward(mm, dd)
    np.testing.assert_allclose(dd.cam_xpos, d.cam_xpos, atol=1e-10)
    np.testing.assert_allclose(dd.cam_xmat, d.cam_xmat, atol=1e-10)
    np.testing.assert_allclose(dd.geom_xpos[: m.ngeom], d.geom_xpos, atol=1e-8)
    assert mm.ngeom == m.ngeom + 1 and dd.ncon == baseline == 0
    probe = mm.geom("probe").id

    def touch(at, j):
        dd.qpos[m.nq : m.nq + 3] = at
        mj.mj_forward(mm, dd)
        return any(j in c.geom and probe in c.geom and c.dist < 0 for c in dd.contact)

    targets = [name for item in cams.values() for name in item["collisions"]]
    extra = [
        m.geom(i).name
        for i in range(m.ngeom)
        if m.geom(i).name.endswith("_collision") and m.geom(i).name not in targets
    ]
    for name in targets + extra:
        i = mm.geom(name).id
        r = d.geom_xmat[i].reshape(3, 3)
        if m.geom_type[i] == mj.mjtGeom.mjGEOM_BOX:
            v = np.array([0.0, 0.0, m.geom_size[i, 2]])
        else:
            assert m.geom_type[i] == mj.mjtGeom.mjGEOM_MESH
            g = m.geom_dataid[i]
            pts = m.mesh_vert[m.mesh_vertadr[g] : m.mesh_vertadr[g] + m.mesh_vertnum[g]]
            v = pts[pts[:, 2].argmax()]
        loc = d.geom_xpos[i] + r @ v
        assert touch(loc + 0.0007 * r[:, 2], i), name + " probe did not touch"
        assert not touch(loc + 0.020 * r[:, 2], i), name + " did not separate"
    clearance = {}
    for side, (attrs, pads, joints) in arms.items():
        fingers = [
            i
            for i in range(m.ngeom)
            if m.body(m.geom_bodyid[i]).name in pads and m.geom_group[i] == 3
        ]
        assert fingers
        proxies = [m.geom(n).id for n in targets if n.startswith(side + "_")]
        delta = attrs["gap_max"]
        pos = np.array([m.jnt_qposadr[m.joint(j).id] for j in joints])
        minima = {}
        gap_values = np.linspace(0, delta, round(np.ceil(1000 * delta - 1e-8)) + 1)
        for gap in gap_values:
            q = min(0.04, (delta - gap) * 0.5) if attrs["reverse"] else gap * 0.5
            d.qpos[pos] = [q, q * attrs["sign"]]
            mj.mj_forward(m, d)
            for j in proxies:
                piece = "housing" if "housing" in m.geom(j).name else "support"
                dist = (
                    min(
                        float(mj.mj_geomDistance(m, d, i, j, 0.5, None))
                        for i in fingers
                    )
                    * 1000
                )
                if dist < minima.get(piece, {}).get("min_mm", 999):
                    minima[piece] = dict(
                        min_mm=round(dist, 4), gap_mm=round(1000 * gap, 4)
                    )
        clearance[side] = dict(
            max_opening_mm=round(delta * 1000, 4), samples=len(gap_values), **minima
        )
    for scan in clearance.values():
        assert all(
            item["min_mm"] > 0.0 for item in scan.values() if isinstance(item, dict)
        ), scan
    return dict(
        robot=robot,
        model_sha256=digest,
        cameras=cams,
        standby_contacts=baseline,
        contact_and_release=len(targets),
        additional_checked=extra,
        clearance=clearance,
    )


def render(robot, m, d, directory):
    from PIL import Image

    directory.mkdir(parents=True, exist_ok=True)
    with mj.Renderer(m, height=480, width=640) as rd:
        opt = mj.MjvOption()
        opt.geomgroup[:] = 0
        opt.geomgroup[2] = 1
        for i in range(m.ncam):
            name = m.cam(i).name
            rd.update_scene(d, camera=name, scene_option=opt)
            pixels = rd.render()
            assert pixels.std() > 0.01
            Image.fromarray(pixels).save(directory / (robot + "-" + name + ".png"))
        # Frame all visible parts for a whole-body inspection.
        visible = m.geom_group == 2
        R = d.geom_xmat[visible].reshape(-1, 3, 3)
        bb = m.geom_aabb[visible]
        centers = d.geom_xpos[visible] + np.einsum("ijk,ik->ij", R, bb[:, :3])
        radii = np.einsum("ijk,ik->ij", np.abs(R), bb[:, 3:])
        lo, hi = (centers - radii).min(0), (centers + radii).max(0)
        cam = mj.MjvCamera()
        mj.mjv_defaultFreeCamera(m, cam)
        cam.lookat[:] = 0.5 * (hi + lo)
        cam.elevation = -15
        cam.azimuth = 160 if m.ncam == 3 else 225
        cam.distance = 1.65 * max(hi - lo)
        rd.update_scene(d, camera=cam, scene_option=opt)
        Image.fromarray(rd.render()).save(directory / (robot + "-full.png"))
        # Hide the visible case at each mount, then show the actual collision surfaces.
        # These settings affect only the in-memory diagnostic image.
        opt.geomgroup[3] = 1
        rgba = m.geom_rgba.copy()
        mat = m.geom_matid.copy()
        try:
            for i in range(m.ngeom):
                name = m.geom(i).name
                if m.geom_group[i] == 3:
                    m.geom_matid[i] = -1
                    m.geom_rgba[i] = (
                        (
                            [1, 0.38, 0.05, 1]
                            if "housing" in name
                            else [0.05, 0.7, 0.65, 1]
                        )
                        if name.endswith("_collision") and "riser" not in name
                        else [0, 0, 0, 0]
                    )
                elif (
                    name.startswith(("left_", "right_", "head_", "auxL_", "auxR_"))
                    and name.endswith("_visual")
                ) or m.body(m.geom_bodyid[i]).name.startswith("Link8_"):
                    m.geom_matid[i] = -1
                    m.geom_rgba[i, 3] = 0
            rd.update_scene(d, camera=cam, scene_option=opt)
            Image.fromarray(rd.render()).save(directory / (robot + "-collision.png"))
        finally:
            m.geom_rgba[:] = rgba
            m.geom_matid[:] = mat


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "robots", nargs="*", help="Registered robot IDs (default: all assemblies)"
    )
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--report", type=Path)
    ap.add_argument("--render", type=Path)
    a = ap.parse_args()
    reports = []
    for key in a.robots or [k for k in available() if "assembly" in resolve(k).options]:
        robot = resolve(key)
        path = robot.folder / robot.options["assembly"]
        m, chains, _ = rig.compile_model(key)
        d = mj.MjData(m)
        motion.standby(m, d, key, [motion.Arm(m, chain) for chain in chains])
        print(key, m.ncam, "cameras, standby contacts", d.ncon, flush=True)
        if a.render:
            render(key, m, d, a.render)
        if a.check or a.report:
            run = check(key, path, m, d)
            reports.append(run)
            print(
                "Probe tests passed:",
                run["contact_and_release"],
                "| Jaw tests:",
                run["clearance"],
                flush=True,
            )
    if a.report:
        a.report.write_text(
            json.dumps(reports, indent=2, ensure_ascii=False), encoding="utf-8"
        )
