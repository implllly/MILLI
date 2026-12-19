"""Physical camera inventory and controlled joints are separate contracts."""
AC_VIEWS = ("head", "left_wrist", "right_wrist")
HANDS = ("auto", "left", "right")


def ac_camera_geom(name):
    """Camera assembly geoms are named separately from the AC-One links and pads."""
    return name.startswith(("head_", "left_", "right_")) and name.endswith(("_visual", "_collision"))


def ac_shapes(model, folder):
    """Send link-local AC-One meshes in mm to the industrial Cycles workers."""
    import mujoco as mj
    import numpy as np
    from scipy.spatial.transform import Rotation

    shapes = []
    arrays = {}
    for i in np.flatnonzero((model.geom_group == 2) & (model.geom_type == mj.mjtGeom.mjGEOM_MESH)):
        geom = model.geom(i)
        j = model.geom_dataid[i]
        source = model.mesh(j).name
        name = source.removeprefix("hi_")
        row = dict(type="robot", body=model.body(model.geom_bodyid[i]).name, link=name)
        # Original recordings use simplified meshes with separate full-resolution CAD.
        # The assembly already contains full-resolution links and camera hardware.
        camera = ac_camera_geom(geom.name)
        if source.startswith("hi_") or camera:
            v = model.mesh_vertadr[j]
            f = model.mesh_faceadr[j]
            vertices = model.mesh_vert[v:v + model.mesh_vertnum[j]]
            rotation = Rotation.from_quat(np.roll(geom.quat, -1)).as_matrix()
            arrays[f"v{i}"] = ((vertices @ rotation.T + geom.pos) * 1000).astype(np.float32)
            arrays[f"f{i}"] = model.mesh_face[f:f + model.mesh_facenum[j]]
            row["geometry"] = int(i)
            if camera:
                row["rgb"] = geom.rgba[:3].tolist()
        shapes.append(row)
    if arrays:
        np.savez(folder / "ac_meshes.npz", **arrays)
    return shapes


def complete_parked_left(root, assets):
    """Attach the original optical frame to a one-chain AC-One XML tree."""
    from xml.etree import ElementTree as ET

    if root.find(".//camera[@name='left_wrist']") is None:
        camera = ET.parse(assets / 'dual.xml').find(".//camera[@name='left_wrist']")
        root.find(".//body[@name='left_link6']").append(camera)
    return root


def control_hand(env):
    """Read the actuator chain. Camera order and archived demos are not evidence."""
    if env.arm != "ac":
        return "single"
    servos = getattr(env, "servos", ())
    if len(servos) == 2:
        return "both"
    # USB / headers can address either block of a dual model. Ethernet and
    # M3 have one moving chain at offset zero, independent of its side.
    servo = getattr(env, "servo", None)
    offset = getattr(servo, "off", 0)
    joint = env.a.m.joint(offset).name
    if joint not in ("left_j1", "right_j1"):
        raise ValueError(f"unrecognized AC-One actuator origin: {joint}")
    return joint.split("_")[0]


def wrist_for(env):
    hand = control_hand(env)
    if hand == "single":
        return env.protocol.cameras[1]
    if hand == "both":
        return "both"
    return hand + "_wrist"


def check_hand(hand, arm):
    if hand not in HANDS or (arm != "ac" and hand != "auto"):
        raise ValueError("hand must be auto, left or right. Only AC-One has a hand selector.")


def check_route(env, requested):
    selected = control_hand(env)
    if requested != "auto" and selected != requested:
        raise ValueError(f"requested {requested} hand, but this case controls {selected}. "
                         "The layout and command channels have not been remapped.")
    return selected


def check_mounts(env, station):
    """Check the names, parent links and extrinsics in the model used for RGB."""
    if env.arm != "ac" or not env.protocol.has_rgb:
        return
    import numpy as np
    from usbbay.bimanual import cams, dual

    # The M3 capture worker remaps its active joints into the complete rig.
    m = dual if station == 4 else env.a.m
    for key in AC_VIEWS:
        sensor, ref = m.camera(key), dual.camera(key)
        if m.body(sensor.bodyid.item()).name != cams[key]["parent"]:
            raise ValueError("camera on the wrong link: " + key)
        if not np.allclose(sensor.pos, ref.pos, rtol=0., atol=1.e-8):
            raise ValueError("camera translation mismatch: " + key)
        if abs(np.dot(sensor.quat, ref.quat)) < 1.-1.e-8:
            raise ValueError("camera rotation mismatch: " + key)
