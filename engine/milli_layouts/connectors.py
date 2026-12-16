"""Connector trays. All distances in mm, angles in degrees and +y is robot left."""
from .sampling import Infeasible, pose

NAMES = {1: "rj45", 2: "usb_c", 3: "usb_a"}


def tray(draw):
    from workpose import Placement

    r = draw.rng()
    # Pick an approach sector, then continuous locations in the sector. Do not
    # select a hand: the preflight compares both sides and both wrist directions.
    sign = r.choice([-1, 1])
    yaw = sign * r.uniform(32, 106)
    return Placement(
        r.uniform(354, 451),
        r.uniform(-75, 75) + sign * 27,
        yaw,
        r.uniform(-21, 13),
        r.uniform(-18, 21),
        r.uniform(31, 51),
    )


def build(task, draw, settings, *, hand='auto'):
    if task.station == 5:
        return header(task, draw, settings, hand)
    if task.arm != "ac":
        if task.station == 1:
            from .network import network

            return network(task, draw, settings)
        return usb(task, draw, settings)

    from workpose import Unavailable, open_choice, select

    from workpose.design import fixture
    proposed = tray(draw)
    conf = fixture(NAMES[draw.station], proposed, draw.seed)
    if draw.station == 1:
        in_frame(1, conf.start(), conf.target(), conf.H)
    else:
        in_frame(draw.station, conf.world(conf.source()), conf.origin, conf.R)
    try:
        choice = select(NAMES[draw.station], draw.seed, proposed,
                        side=None if hand == 'auto' else hand[0].upper())
    except Unavailable as exc:
        reasons = exc.record["rejected_layout"]
        raise Infeasible(reasons[0] if reasons else "no_clear_grasp") from exc
    env = open_choice(choice, **settings)
    c = env.c
    source, target = (c.start(), c.target()) if draw.station == 1 else (c.world(c.source()), c.origin)
    return env, pose(
        source, target, c.angle, hand=choice.mount.side, flipped=choice.mount.tail,
        pitch_deg=choice.mount.pitch,
    )


def in_frame(station, source, target, R, *, camera=None):
    """Keep the whole grippable envelope and mouth inside the fixed head FOV.

    This checks projection, not opaque line of sight. Do not rotate or zoom the
    on-board imager to rescue a sample. It must still be possible to see the
    front of the target, though its opening need not be fronto-parallel.
    """
    import numpy as np
    length, half, height = {1: (46, 8, 8), 2: (27, 7, 5), 3: (36, 10, 7)}[station]
    corners = np.array([[x, y, z] for x in (-length, 0)
                        for y in (-half, half) for z in (-height, height)])
    face = np.array([[0, y, z] for y in (-9, 9) for z in (-7, 7)])
    outline = np.vstack((source + corners @ R.T, target + face @ R.T))
    if camera is None:
        import mujoco as mj
        from workpose.kinematics import project, m
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        eye = d.camera("head").xpos * 1000.0
        px = project(outline)
    else:
        eye, transform, f = camera
        ray = (outline - eye) @ transform * [1.0, -1.0, -1.0]
        if np.min(ray[:, 2]) <= 6.0:
            raise Infeasible("behind_head")
        px = f * ray[:, :2] / ray[:, 2:] + [319.5, 239.5]
    if np.minimum(px, [639, 479] - px).min() < 18:
        raise Infeasible("head_border")
    direction = target - eye
    if direction @ R[:, 0] < 0.10 * np.linalg.norm(direction):
        raise Infeasible("port_facing_away")


def usb(task, draw, settings):
    from openports.bay import encode, decode
    from openports.reach import Unsupported
    from openports.scene import config
    from toolspace import make
    from toolspace.contact import Detailed

    # Check the actual loose cable and pedestal before selecting a grasp.
    # Use the same quantized geometry as the released USB encoder/decoder.
    station = NAMES[draw.station]
    code = encode(station, task.arm, draw.seed, tray(draw))
    _, _, placement = decode(code, task.task, task.arm)
    c = config(station, placement, draw.seed)
    probe = Detailed(task.arm, c)
    if probe.d.ncon:
        raise Infeasible("stock_contact")
    in_frame(draw.station, c.world(c.source()), c.origin, c.R, camera=head_frame(probe))
    del probe
    try:
        env = make(station, task.arm, draw.seed, placement, **settings)
    except Unsupported as exc:
        raise Infeasible("no_clear_grasp") from exc
    c = env.c
    try:
        source = c.world(c.source())
        in_frame(task.station, source, c.origin, c.R, camera=head_frame(env.a))
        return env, pose(source, c.origin, c.angle, hand="single")
    except Exception:
        env.close()
        raise


def head_frame(a):
    import numpy as np
    import mujoco as mj
    d = mj.MjData(a.m)
    mj.mj_forward(a.m, d)
    cam = d.camera("head")
    f = 240.0 / np.tan(np.deg2rad(a.m.camera("head").fovy[0] * 0.5))
    return cam.xpos.copy() * 1000.0, cam.xmat.copy().reshape(3, 3), f


def header(task, draw, settings, hand):
    from precisionheader import make
    from precisionheader.design import Layout, sample
    from precisionheader.planning import Unavailable

    rng = draw.rng()
    family = rng.choice(("centre", "transfer", "extended"))
    # Each profile separates the stock fixture and the PCB differently.
    # Use a continuous independent translation and rotation for each.
    base = sample(int(rng.integers(2**32)), profile=family)
    def yaw(x):
        return (x + 180.0) % 360.0 - 180.0
    try:
        p = Layout(
            base.x + rng.uniform(-21, 26), base.y + rng.uniform(-21, 21),
            yaw(base.yaw + rng.uniform(-13, 13)),
            base.tray_x + rng.uniform(-24, 25), base.tray_y + rng.uniform(-21, 21),
            yaw(base.tray_yaw + rng.uniform(-16, 16)), base.radius,
        )
    except ValueError as exc:
        raise Infeasible("tray_footprint") from exc
    try:
        env = make(task.arm, draw.seed, p, hand=hand, **settings)
    except Unavailable as exc:
        raise Infeasible("no_clear_grasp") from exc
    c = env.c
    return env, pose(c.world(c.src), c.at, p.yaw, hand=c.hand if task.arm == "ac" else "single", magazine_deg=p.tray_yaw)
