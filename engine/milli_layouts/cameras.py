"""Bind the complete platform imager set without changing the action adapter.

Single-active-arm AC-One fixtures have a parked second wrist. A physical wrist
is not an additional action block. Never expose an orbit or a review camera.
"""
from copy import deepcopy
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from gymnasium import spaces

DUAL = ("head", "left_wrist", "right_wrist")


def _ethernet(env):
    """Compile a camera-only copy and drive it from solver qpos, without
    modifying the joint inventory, the original model or its contact state."""
    from ethernet.export import Frame
    from usbbay.bimanual import cams

    src = Path("workbench/precisioncell/data/dual.xml")
    a = env.a
    xml = deepcopy(a.a.root)
    for key in DUAL:
        if key not in {a.m.cam(i).name for i in range(a.m.ncam)}:
            sensor = ET.parse(src).find(f".//camera[@name='{key}']")
            parent = xml.find(f".//body[@name='{cams[key]['parent']}']")
            if sensor is None or parent is None or key == "head":
                raise ValueError("calibrated parked wrist is missing")
            parent.append(sensor)
    model = mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))
    # Names and kinematics of both arms and the workpiece must agree.
    if (model.nq, model.nbody, model.ngeom) != (a.m.nq, a.m.nbody, a.m.ngeom):
        raise RuntimeError("camera clone changed geometry")
    for key in ("body_pos", "body_quat", "jnt_qposadr", "jnt_axis", "geom_bodyid"):
        if not np.array_equal(getattr(a.m, key), getattr(model, key)):
            raise RuntimeError("camera clone mismatch: " + key)
    view = SimpleNamespace(m=model, c=a.c)
    native = env._rgb

    def capture(name):
        if env.f is None:
            p = env.protocol
            env.f = Frame(view, p.width, p.samples, p.render_threads)
            env.folder = tempfile.TemporaryDirectory(dir="experiments/rj45")
        return native(name)

    env._rgb = capture
    return model


def install(t, env, enabled):
    """Return the public interface when a two-camera adapter was extended."""
    from precisionbench.evaluation import describe
    from usbbay.bimanual import cams, dual

    p = env.protocol
    if not enabled or not p.has_rgb or t.arm != "ac" or p.cameras == DUAL:
        return None
    if len(p.cameras) != 2 or p.cameras[0] != "head" or p.cameras[1] not in DUAL[1:]:
        raise ValueError("unknown AC-One capture rig")
    interface = describe(env, t)
    if t.station == 1:
        m = _ethernet(env)
    elif t.station == 4:
        # The existing M3 capture worker already maps the right kinematic
        # chain into dual.xml and supplies its left hand at the parked pose.
        m = dual
    else:
        m = env.a.m
        if t.station == 5:
            env.a.cameras = DUAL
    for key in DUAL:
        i = m.camera(key).id
        ref = dual.camera(key)
        if m.body(int(m.cam_bodyid[i])).name != cams[key]["parent"]:
            raise ValueError("camera on the wrong link: " + key)
        if not np.allclose(m.cam_pos[i], ref.pos, rtol=0., atol=1.e-8):
            raise ValueError("camera translation mismatch: " + key)
        if abs(np.dot(m.cam_quat[i], ref.quat)) < 1.-1.e-8:
            raise ValueError("camera rotation mismatch: " + key)
    env.protocol = replace(p, cameras=DUAL).validate()
    env.observation_space["images"] = spaces.Dict({
        k: spaces.Box(0, 255, shape=(p.width*3//4, p.width, 3), dtype=np.uint8) for k in DUAL
    })
    calibration = interface.calibration
    if calibration is not None:
        payload = [calibration.calibration_sha256, [(k, cams[k]) for k in DUAL]]
        digest = sha256(json.dumps(payload, ensure_ascii=True, sort_keys=True).encode()).hexdigest()
        calibration = replace(calibration, calibration_sha256=digest,
                              calibration_type=calibration.calibration_type + "-mounted3")
    return replace(interface, cameras=DUAL, calibration=calibration)
