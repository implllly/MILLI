"""Physical camera inventory and controlled joints are separate contracts."""
AC_VIEWS = ("head", "left_wrist", "right_wrist")
HANDS = ("auto", "left", "right")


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
