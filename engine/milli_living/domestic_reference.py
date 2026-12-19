"""Privileged reproducibility checks for prototypes.

Plans read the initial geometry on the evaluator side. The public protocol
receives only joint positions and aperture commands. Never modify the layout
or simulator state while producing or executing a plan.
"""

import numpy as np
from scipy.spatial.transform import Rotation

from engine.milli_robots.motion import ReachError
from .reference import Path as JointPath
from .roster import yaw


# The prototype Cartesian waypoints were specified for a work face 1.1 mm
# below the TCP. Keep that surface on the planned path as the wrist rotates.
class Path(JointPath):
    def __init__(self, env):
        super().__init__(env.d, env.arms, env.protocol.hz)
        self.offset = 0.0
        if env.task.arm in ("piper", "dual_piper"):
            m, d = env.m, env.d
            point, R = self.xyz[0]
            pad = m.geom(m.body(env.arms[0].pads[0]).name + "/pad_tip").id
            projected = abs(R[:, 2] @ d.geom_xmat[pad].reshape(3, 3)) @ m.geom_size[pad]
            below = projected - (d.geom_xpos[pad] - point) @ R[:, 2]
            self.offset = round(below - 0.0011, 7)

    def move(self, arm, label, seconds, p=None, U=None, jaw=None):
        if p is not None and self.offset:
            axis = self.xyz[self.arms.index(arm)][1] if U is None else U
            p = np.asarray(p) + axis[:, 2] * self.offset
        super().move(arm, label, seconds, p, U, jaw)


# Fixed examples for repeatable engineering tests, never used for policy evaluation.
EXAMPLE_SEEDS = {
    "life/yellow-leaf": 4,
    "life/keycap": 1,
    "life/laptop-usbc": 5,
    "life/laptop-power": 5,
    "life/remote": 80,
    "life/zip-bag": 4,
    "life/refill": 20,
    "life/change-refill": 20,
    "life/bottle": 2,
    "life/ear-tip": 16,
    "life/door-key": 0,
    "life/shirt-button": 41,
    "life/lockbox": 3,
}

FAULTS = {
    "life/lockbox": (
        "insert",
        "turn",
    ),
    "life/shirt-button": ("press",),
    "life/door-key": (
        "insert",
        "turn",
    ),
    "life/ear-tip": (
        "shallow",
        "across",
    ),
    "life/bottle": (
        "press",
        "partial",
    ),
    "life/zip-bag": ("skip",),
    "life/yellow-leaf": ("open",),
    "life/keycap": ("offset",),
    "life/laptop-power": ("shallow",),
    "life/laptop-usbc": ("shallow",),
    "life/remote": ("one",),
    "life/refill": ("short",),
    "life/change-refill": ("reuse", "empty"),
}


def seal(env, fault):
    """Six overlapping presses using the Piper pad's 20 mm flat.

    In the negative control, leave one station between two presses untouched.
    """
    from .zip_section import MOUTH, X

    path = Path(env)
    arm = env.arms[0]
    base = env.d.body("pouch")
    R = base.xmat.reshape(3, 3)
    azimuth = np.arctan2(R[1, 0], R[0, 0])
    U = yaw((azimuth + np.pi / 2) % np.pi - np.pi / 2)
    indices = [1, 4, 7, 10, 13, 15] if not fault else [1, 4, 8, 11, 14, 15]
    for i, k in enumerate(indices):
        center = base.xpos + R @ (np.array([X[k], MOUTH, 0.0]) * 0.001)
        p = np.r_[center[:2], 0.0]
        if not i:
            path.move(arm, "hover", 1.45, p + [0, 0, 0.035], U, 0.0003)
        path.move(arm, "align", 0.34, p + [0, 0, 0.009])
        path.move(arm, f"press_{k}", 0.28, p + [0, 0, 0.0027])
        path.move(arm, "dwell", 0.14)
        path.move(arm, "release", 0.26, p + [0, 0, 0.009])
    path.move(arm, "lift", 0.42, p + [0, 0, 0.048])
    path.move(arm, "wait", 0.30)
    path.side = arm.side
    return path


def pluck(env, fault):
    """Enter the canopy obliquely, close across the petiole, pull axially."""
    path = Path(env)
    arm = env.arms[0]
    scene = env.scene
    root = env.d.xpos[scene.roots[0]]
    v = env.d.xpos[scene.blades[0]] - root
    t = v / np.linalg.norm(v)
    n = np.cross([0.0, 0.0, 1.0], t)
    n /= np.linalg.norm(n)
    local = np.column_stack((t, n, np.cross(t, n)))
    R = (
        local
        @ Rotation.from_euler("y", 45.0, degrees=True).as_matrix()
        @ np.diag([-1.0, -1.0, 1.0])
    )
    h = R[:, 2]
    p = root + 0.41 * v + 0.0001 * h
    path.move(arm, "seek", 1.42, p + 0.070 * h, R, 0.009)
    path.move(arm, "near", 0.69, p + 0.015 * h)
    path.move(arm, "slide", 0.53, p)
    path.move(arm, "close", 0.32, jaw=0.0034 if fault else 0.00062)
    path.move(arm, "pinch", 0.13)
    path.move(arm, "pull", 0.64, p + 0.062 * t)
    path.move(arm, "hold", 0.49)
    path.side = arm.side
    return path


def install_cap(env, fault):
    """Grip the second skirt section and release before pressing the crown.

    A blank DSA cap admits either orientation 180 degrees apart. Search
    both arms and both pairs of side walls, minimizing joint travel.
    """

    cap = env.d.body("keycap")
    switch = env.d.body("switch")
    pick = np.r_[cap.xpos[:2], 0.0]
    fit = switch.xpos.copy()
    A = np.arctan2(cap.xmat[3], cap.xmat[0])
    B = np.arctan2(switch.xmat[3], switch.xmat[0])
    if fault:
        fit += yaw(B) @ [0.004, 0.0, 0.0]
    height = 0.00512
    trials = []
    for arm in env.arms:
        home = arm.read(env.d)[:-1]
        for i in range(4):
            U = yaw(A + i * np.pi / 2)
            for j in (i, i + 2):
                W = yaw(B + j * np.pi / 2)
                q, cost = home, 0.0
                try:
                    for x, H in (
                        (pick + [0, 0, 0.055], U),
                        (pick + [0, 0, height], U),
                        (fit + [0, 0, 0.043], W),
                        (fit + [0, 0, 0.006], W),
                    ):
                        b = arm.solve(x, H, q)
                        cost += np.linalg.norm(b - q)
                        q = b
                except ReachError:
                    continue
                trials.append((cost, arm, U, W))
    for _, arm, U, W in sorted(trials, key=lambda k: k[0]):
        path = Path(env)
        try:
            path.move(arm, "approach", 1.47, pick + [0, 0, 0.045], U, 0.0245)
            path.move(arm, "lower", 0.56, pick + [0, 0, height])
            path.move(arm, "close", 0.35, jaw=0.0155)
            path.move(arm, "pinch", 0.13)
            path.move(arm, "lift", 0.64, pick + [0, 0, 0.063])
            path.move(arm, "carry", 1.06, fit + [0, 0, 0.044], W)
            path.move(arm, "ready", 0.52, fit + [0, 0, 0.012 + height])
            path.move(arm, "index", 0.38, fit + [0, 0, 0.0026 + height])
            path.move(arm, "release", 0.22, jaw=0.01682)
            path.move(arm, "clear", 0.33, fit + [0, 0, 0.025])
            path.move(arm, "compress", 0.35, jaw=0.0005)
            path.move(arm, "push", 0.5, fit + [0, 0, 0.0101 - 0.00364])
            path.move(arm, "press", 0.19)
            path.move(arm, "rebound", 0.41, fit + [0, 0, 0.023])
            path.move(arm, "wait", 0.25)
        except ReachError:
            continue
        path.side = arm.side
        return path
    raise ReachError("No continuous upright transfer to this switch")


def connect_dc(e, fault):
    """Approach the barrel jack at a shallow pitch, then straighten under load.

    All positions below are TCP targets in millimetres. The final insertion
    follows the spring, keeping the cable off the case during release.
    """

    def ry(a):
        return Rotation.from_euler("y", a, degrees=True).as_matrix()

    def rz(a):
        return Rotation.from_euler("z", a, degrees=True).as_matrix()

    path = JointPath(e.d, e.arms, e.protocol.hz)
    a = e.arms[0]
    plug = yaw(e.scene.heading)
    port = yaw(e.scene.angle)
    take = e.scene.start.copy().astype(float) - plug[:, 0] * 20.4
    take[2] = 7.88
    home = e.d.body("notebook").xpos.copy()

    def move(lab, sec, xyz=None, U=None, g=None):
        path.move(a, lab, sec, xyz, U, g)

    move("approach", 1.42, (take + [0, 0, 33]) * 0.001, plug @ ry(-10), 0.018)
    move("reach", 0.65, take * 0.001)
    move("align", 0.10)
    move("close", 0.28, g=0.00732)
    move("pinch", 0.16)
    move("lift", 0.71, (take + [0, 0, 37]) * 0.001)
    move("wait", 0.12)

    def seat(lab, t, x, y, z, pitch, az=-0.3):
        move(
            lab, t, home + port @ np.array([x, y, z]) * 0.001, port @ rz(az) @ ry(pitch)
        )

    seat("carry", 1.26, -37.86, 0, 26.26, -7.45, 0)
    move("settle", 0.1)
    seat("lower", 0.83, -37.72, 0.04, 3.6, -5.48)
    move("settle", 0.08)
    seat("align", 0.55, -37.61, 0.03, 3.81, -4.26)
    seat("approach", 0.72, -31.5, 0.04, 3.89, -3.79)
    move("index", 0.18)
    seat("meet", 0.88, -28.57, 0.05, 4.025, -3.0)
    move("index", 0.18)
    if not fault:
        seat("insert", 1.04, -21.34, 0.03, 4.42, -0.56)
        seat("index", 0.18, -21.39, 0.04, 4.50, 0.06)
        seat("seat", 0.28, -21.28, 0.04, 4.62, 0.88)
    move("release", 0.37, g=0.019)
    seat("withdraw", 0.68, -37.0, 0.04, 35.0, 0.88)
    move("wait", 0.54)
    path.side = a.side
    return path


def connect_power(env, fault):
    """Lay out the lift and insertion relative to the actual port and plug.

    Small wrist corrections compensate an estimated slip under cable load.
    The allowed target poses and forces are identical to a policy episode.
    """

    scene = env.scene
    arm = env.arms[0]
    if scene.kind != "usb-c":
        return connect_dc(env, fault)
    x, z, gap = -19.6, -1.5, 10.5
    pitch, roll = 0.19, -0.18
    dy, dz, feed = -0.024, 0.084, 0.0
    start, end = -11.0, -0.51
    if fault:
        end -= 2.3
    plug = yaw(scene.heading)
    B = yaw(scene.angle)
    take = scene.start * 0.001 + plug @ [x * 0.001, 0.0, z * 0.001]
    port = env.d.body("notebook").xpos

    def position(distance, drop=0.0):
        return port + B @ [(x + distance) * 0.001, dy * 0.001, (z + dz + drop) * 0.001]

    approach = position(start)
    last = position(-1.0)
    home = arm.read(env.d)[:-1]
    poses = []
    for sign in (-1, 1):
        flip = np.diag([float(sign), float(sign), 1.0])
        U = plug @ flip
        V = B @ Rotation.from_euler("y", pitch, degrees=True).as_matrix() @ flip
        q, cost = home, 0.0
        try:
            for point, H in [
                (take + [0, 0, 0.045], U),
                (take, U),
                (take + [0, 0, 0.038], U),
                (approach + [0, 0, 0.031], V),
                (approach, V),
                (last, V),
            ]:
                b = arm.solve(point, H, q)
                cost += np.linalg.norm(b - q)
                q = b
        except ReachError:
            continue
        poses.append((cost, U, V))
    for _, U, V in sorted(poses, key=lambda trial: trial[0]):
        V = V @ Rotation.from_euler("x", roll, degrees=True).as_matrix()
        path = Path(env)
        try:
            path.move(arm, "approach", 1.36, take + [0, 0, 0.036], U, 0.017)
            path.move(arm, "reach", 0.61, take)
            path.move(arm, "close", 0.32, jaw=gap * 0.001)
            path.move(arm, "pinch", 0.12)
            path.move(arm, "lift", 0.55, take + [0.0, 0.0, 0.029])
            path.move(arm, "carry", 1.10, approach + [0.0, 0.0, 0.021], V)
            path.move(arm, "lower", 0.55, approach)
            path.move(arm, "ready", 0.16)
            path.move(arm, "meet", 0.33, approach + 0.0042 * B[:, 0])
            path.move(
                arm, "press", 1.0, last + B @ [(end + 1.0) * 0.001, 0.0, feed * 0.001]
            )
            path.move(arm, "wait", 0.24)
            path.move(arm, "release", 0.31, jaw=0.017)
            path.move(arm, "withdraw", 0.50, last + B @ [-0.02, 0, 0.03])
            path.move(arm, "hold", 0.39)
        except ReachError:
            continue
        path.side = arm.side
        return path
    raise ReachError("No continuous transfer between cable and laptop")


def load_cells(env, fault):
    """Tilt each AA into the bay. Drag the jacket back and press it flat.

    All moves are in the handset frame. Choose the order and finger approach
    by the travel needed for both cells, which are interchangeable.
    """
    from itertools import product

    from .remote import REST

    arm = env.arms[0]
    layout = env.scene.layout
    angles, points = layout["yaw_rad"], layout["xyz_mm"]
    home = np.array(points[0])
    home[2] = REST
    pack = yaw(angles[0])

    def slope(degrees):
        return Rotation.from_euler("y", -degrees, degrees=True).as_matrix()

    def options(cell, slot):
        C = yaw(angles[cell])
        B = pack @ np.diag([float(slot), float(slot), 1.0])
        base = home + pack @ [0.0, -slot * 7.25, 0.0]
        source = np.array(points[cell])
        source[2] = 7.15
        pick = 0.001 * (source + C @ [9.0, 0.0, 0.38])

        def place(x, z, theta=23.0):
            return 0.001 * (base + B @ ([x, 0.0, z] + slope(theta) @ [34.2, 0.0, 0.38]))

        for sign in (1, -1):
            H = np.diag([float(sign), float(sign), 1.0])
            U, V = C @ H, B @ slope(23.0) @ H
            q, cost = arm.read(env.d)[:-1], 0.0
            try:
                for p, Q in (
                    (pick + [0, 0, 0.041], U),
                    (pick, U),
                    (pick + [0, 0, 0.056], U),
                    (place(-19.7, 43.14), V),
                    (place(-19.7, 8.14), V),
                    (place(-23.86, 8.14), V),
                    (place(-23.86, 28.14), V),
                ):
                    b = arm.solve(p, Q, q)
                    cost += np.linalg.norm(b - q)
                    q = b
            except ReachError:
                continue
            yield cost, pick, place, U, V, H, B

    trials = []
    for first, last in ((1, 2), (2, 1)):
        for side in (-1, 1):
            for a, b in product(options(first, side), options(last, -side)):
                trials.append((a[0] + b[0], (a, b)))

    for _, choices in sorted(trials, key=lambda x: x[0]):
        path = Path(env)
        try:
            for i, (_, pick, place, U, V, H, B) in enumerate(choices):
                if i and fault:
                    break

                def move(label, t, p=None, R=None, gap=None):
                    path.move(arm, f"cell_{i + 1}_{label}", t, p, R, gap)

                move("approach", 1.41, pick + [0, 0, 0.043], U, 0.021)
                move("reach", 0.52, pick)
                move("close", 0.31, gap=0.01288)
                move("pinch", 0.13)
                move("lift", 0.55, pick + [0, 0, 0.058])
                move("carry", 1.42, place(-19.7, 43.14), V)
                move("lower", 0.65, place(-19.7, 8.14))
                move("settle", 0.13)
                move("compress", 0.42, place(-23.86, 8.14))
                move("tilt", 0.27, place(-23.86, 8.14, 21.5), V @ H @ slope(-1.5) @ H)
                move("release", 0.23, gap=0.019)
                move("withdraw", 0.54, place(-23.86, 53.14, 21.5))
                move("gather", 0.25, gap=0.00025)

                # The rim catches the positive end after the initial drop.
                # Use both closed pads as a thumb, following the slope while
                # compressing the spring and lowering the exposed end.
                origin = np.array(points[0]) + B @ [0.0, -7.25, -0.015]

                def press(label, t, angle, x, z, indent=0.32):
                    A = slope(angle)
                    # The first cell can catch on the positive rim. Follow it
                    # 0.30 mm farther along the pad normal after the drag.
                    extra = (
                        0.30 if i == 0 and label in ("seat", "end", "clear") else 0.0
                    )
                    pos = origin + B @ (
                        [x, 0.0, z] + A @ [32.0, 0.0, 8.25 - indent - extra]
                    )
                    target = pos * 0.001
                    # Move the first stroke away from the pack rim. On the
                    # narrower pad the corner otherwise catches the AA jacket.
                    if i == 0 and label in ("touch", "drag", "seat", "end"):
                        target += (pack[:, 0] * 1.5 + [0.0, 0.0, -0.32]) * 0.001
                    move(label, t, target, B @ A @ H)

                press("above", 0.61, 18.23, -19.5, 6.96, -12.0)
                press("touch", 0.42, 18.23, -19.5, 6.96)
                press("drag", 0.32, 17.5, -21.8, 6.98)
                press("drag", 0.24, 12.0, -22.6, 7.12)
                press("seat", 0.39, 12.0, -25.8, 6.36)
                for k in range(1, 10):
                    u = k / 9.0
                    press("seat", 0.066, 12.0 * (1.0 - u), -25.8, 6.36 + u * 0.99)
                press("end", 0.16, 0.0, -25.8, 7.35)
                press("clear", 0.34, 0.0, -25.8, 7.35, -24.0)
                move("pause", 0.34)
        except ReachError:
            continue
        path.side = arm.side
        return path
    raise ReachError("No continuous approach to both cells and the remote")


def pen_poses(env, fault):
    """Test both equivalent grips. Match signs to keep the nib forward."""
    from .refill import FRONT, HALF, NIB, R

    xy = env.scene.layout["xy_mm"]
    A, B = map(yaw, env.scene.layout["yaw_rad"])
    center = np.r_[xy[0], R]
    p = np.r_[xy[1], 1.58] * 0.001

    def drive(x, h):
        return 0.001 * (center + A @ [x, 0.0, h])

    # Allow for the slight sag of the long tube in the compliant pads.
    mouth = FRONT + HALF
    q = drive(mouth + 6.0, -0.164)
    r = drive(mouth - 44.0, -0.164)
    edge = 12.0
    start = drive(mouth - 44.0 + HALF + NIB + edge + 5.0, 2.38 - R)
    inset = -10.0 if fault else 0.355
    stop = drive(FRONT + NIB + edge - inset, 2.38 - R)
    for arm in env.arms:
        home = arm.read(env.d)[:-1]
        for i in (-1, 1):
            flip = np.diag([i, i, 1.0])
            U, V = B @ flip, A @ flip
            W = A @ Rotation.from_euler("y", 0.215, degrees=True).as_matrix() @ flip
            q0 = home
            cost = 0.0
            try:
                for spot, M in [
                    (p + [0, 0, 0.04], U),
                    (p, U),
                    (p + [0, 0, 0.035], U),
                    (q + [0, 0, 0.04], W),
                    (q, W),
                    (r, W),
                    (start + [0, 0, 0.025], V),
                    (start, V),
                    (stop, V),
                ]:
                    t = arm.solve(spot, M, q0)
                    cost += np.linalg.norm(t - q0)
                    q0 = t
            except ReachError:
                continue
            yield cost, arm, p, q, r, start, stop, U, V, W, A


def feed_refill(path, a, p, q, r, start, stop, U, V, W, A, *, exchange=False):
    def go(label, t, P=None, H=None, w=None):
        path.move(a, label, t, P, H, w)

    go("over", 1.32, p + [0, 0, 0.036], U, 0.012)
    go("pick", 0.61, p)
    go("close", 0.34, w=0.00245)
    go("raise", 0.64, p + [0, 0, 0.043])
    go("transfer", 1.4, q + [0, 0, 0.031], W)
    go("lower", 0.73, q)
    go("pause", 0.21)
    go("enter", 0.55, q + (r - q) * 0.22)
    go("feed", 1.14, r)
    go("letgo", 0.24, w=0.009)
    go("clear", 0.42, r + [0, 0, 0.022])
    # Finish from behind the writing point after the tube enters the bore.
    # Press with the new 20 mm face. A small pitch helps the shoulder
    # clear the 0.35 mm radial clearance at the end of the barrel.
    pitch = A @ Rotation.from_euler("y", 3.0, degrees=True).as_matrix() @ A.T
    height = 0.45 if exchange else 0.75
    above = A @ [0.0, 0.0, height] * 0.001
    offset = A @ [-2.0, 0.0, height] * 0.001
    go("back", 0.72, start + [0, 0, 0.022] + above, pitch @ V, 0.00025)
    go("touch", 0.46, start + above)
    go("push", 1.55, stop + offset)
    if exchange:
        go("seat", 0.23, stop + offset - A[:, 0] * 0.0012)
    go("wait", 0.2)
    go("free", 0.41, stop + offset + A[:, 0] * 0.012)
    go("withdraw", 0.45, stop + offset + [0, 0, 0.036])
    path.side = a.side


def insert_refill(env, fault):
    for _, *route in sorted(pen_poses(env, fault), key=lambda t: t[0]):
        path = Path(env)
        try:
            feed_refill(path, *route)
            return path
        except ReachError:
            continue
    raise ReachError("No continuous approach along the pen axis")


def remove_refill(path, scene, arm, i, fault):
    """Expose the collar from the rear. Regrip the thin tube before lifting."""
    a = scene.layout["yaw_rad"][0]
    center = np.r_[scene.layout["xy_mm"][0], 0.0]
    A = yaw(a)
    V = A @ np.diag([i, i, 1.0])
    # Set the old refill on the side opposite the new one.
    new = np.asarray(scene.layout["xy_mm"][1]) - center[:2]
    park = -91.0 if new @ A[:2, 1] > 0 else 91.0

    def along(x, h, y=0.0):
        return 0.001 * (center + A @ [x, y, h])

    def go(label, t, P=None, H=None, w=None):
        path.move(arm, label, t, P, H, w)

    go("behind", 1.5, along(-100.0, 34.0), V, 0.00025)
    go("descend", 0.55, along(-100.0, 2.43))
    go("push_old", 0.82, along(-68.0, 2.43))
    go("release_old", 0.31, along(-74.0, 2.43))
    go("lift", 0.50, along(-74.0, 28.0), w=0.014)
    go("reach", 1.0, along(68.0, 28.0))
    go("down", 0.51, along(68.0, 3.11))
    go("pinch", 0.38, w=0.00355)
    go("pull", 1.2, along(128.0, 3.11))
    go("reopen", 0.24, w=0.011)
    go("avoid", 0.36, along(128.0, 23.0))
    go("slide", 0.56, along(68.0, 23.0))
    go("lower", 0.41, along(68.0, 3.11))
    go("regrip", 0.36, w=0.00245)
    go("extract", 1.24, along(129.0, 3.11))
    if fault == "reuse":
        go("return_spent", 1.48, along(68.0, 3.11))
        go("loosen", 0.29, w=0.012)
        go("clear", 0.42, along(68.0, 27.0))
        go("back", 0.79, along(158.0, 27.0), w=0.00025)
        go("touch", 0.39, along(158.0, 2.38))
        go("reseat", 1.84, along(67.4, 2.38))
        go("free", 0.46, along(73.0, 2.38))
        go("withdraw", 0.57, along(73.0, 35.0))
        return
    go("carry_old", 0.64, along(129.0, 36.0))
    go("aside", 1.0, along(20.0, 36.0, park))
    go("land", 0.52, along(20.0, 3.2, park))
    go("set_down", 0.29, w=0.012)
    go("raise", 0.58, along(20.0, 41.0, park))


def replace_refill(env, fault):
    for _, arm, *route in sorted(pen_poses(env, ""), key=lambda t: t[0]):
        for sign in (-1, 1):
            path = Path(env)
            try:
                remove_refill(path, env.scene, arm, sign, fault)
                if not fault:
                    feed_refill(path, arm, *route, exchange=True)
                path.side = arm.side
                return path
            except ReachError:
                continue
    raise ReachError("No continuous approach for withdrawal and replacement")


def screw_bottle(env, fault):
    """Panda wrist sweeps with a regrasp between turns on the free PET bottle."""
    from .bottle import PITCH, SKIRT
    from .parts import wrap

    layout = env.scene.layout
    arm = env.arms[0]
    bottle = np.rad2deg(layout["bottle_yaw"])
    cap = np.rad2deg(layout["cap_yaw"])
    # The skirt has 32 contact facets. Center the opposed pads around two
    # of them and regrasp 15 facets further around, below the wrist limit.
    sector = 360.0 / 32
    first = bottle + sector * round((102.0 - bottle) / sector)
    for delta in (0, -2, 2, -4, 4):
        angle = first + delta * sector
        path = Path(env)

        def go(label, t, p=None, deg=None, w=None):
            path.move(
                arm, label, t, p, None if deg is None else yaw(np.deg2rad(deg)), w
            )

        z = 3.6
        p = np.r_[layout["cap_mm"][:2], z] * 0.001

        def above(gap):
            return 0.001 * (
                np.array(layout["bottle_mm"]) + [0.0, 0.0, gap - SKIRT + z - 0.025]
            )

        def clearance(remaining):
            # Follow the lower thread flank, including its axial clearance.
            return max(remaining * PITCH / 360.0 - 0.225, -0.07)

        try:
            go("over", 1.51, p + [0, 0, 0.06], angle + wrap(cap - bottle), 0.049)
            go("down", 0.62, p)
            go("close", 0.33, w=0.0304)
            go("lift", 1.34, p + [0, 0, 0.252])
            go("transfer", 1.32, above(52.0), angle)
            go("align", 0.61, above(11.0))
            remaining = 720.0
            go("lower", 0.51, above(clearance(remaining)))
            go("wait", 0.14)
            if fault == "press":
                go("press", 0.45, above(clearance(remaining) - 0.28))
            else:
                for i in range(2 if fault == "partial" else 5):
                    if i:
                        go("open", 0.24, w=0.046)
                        go("reset", 1.42, above(clearance(remaining)), angle)
                        go("close", 0.24, w=0.0304)
                    step = min(15 * sector, remaining - 15.0)
                    remaining -= step
                    go(
                        "turn",
                        1.91 * step / 180.0,
                        above(clearance(remaining)),
                        angle - step,
                    )
                    go("wait", 0.13)
            go("release", 0.29, w=0.046)
            go("withdraw", 0.61, above(83.0))
            go("settle", 0.32)
            path.side = arm.side
            return path
        except ReachError:
            continue
    raise ReachError("No continuous pickup and turning approach to the closure")


def fit_sleeve(env, fault):
    """Pick an upright ear tip. Insert in the inclined nozzle frame."""
    from .ear_section import AXES, CENTER, ORIGIN

    src = env.d.body("sleeve")
    bud = env.d.body("earpiece")
    L = src.xmat.reshape(3, 3)
    B = bud.xmat.reshape(3, 3)
    if L[2, 2] < 0.98:
        raise ReachError("This example needs the loose sleeve opening facing down")
    T = B @ AXES
    C = bud.xpos * 1000 + B @ (ORIGIN - CENTER)
    z = 4.62
    p = src.xpos + 0.001 * L @ [0.0, 0.0, z]

    def drive(depth):
        return (C + T @ [0.0, 0.0, z - depth]) * 0.001

    depth = 0.7 if fault == "shallow" else 4.0
    twist = np.pi / 2 if fault == "across" else 0.0
    for arm in env.arms:
        for phi in (np.pi / 2, -np.pi / 2):
            H = yaw(phi)
            for s in (0.0, np.pi):
                V = T @ yaw(s + twist) @ H
                path = Path(env)

                def move(*args, **kw):
                    path.move(arm, *args, **kw)

                try:
                    move("over", 1.31, p + [0, 0, 0.04], L @ H, 0.018)
                    move("pick", 0.54, p)
                    move("close", 0.36, jaw=0.0086)
                    move("raise", 0.65, p + [0, 0, 0.049])
                    move("align", 1.35, drive(-28.0), V)
                    move("approach", 0.52, drive(-3.0))
                    move("enter", 0.34, drive(0.4))
                    move("snap", 0.51, drive(depth))
                    move("settle", 0.23)
                    move("loosen", 0.26, jaw=0.018)
                    move("retreat", 0.56, drive(-32.0))
                    move("wait", 0.30)
                    path.side = arm.side
                    return path
                except ReachError:
                    continue
    raise ReachError("No continuous approach to the elliptical nozzle")


def open_cupboard(env, fault):
    """Hand a flat key from a vertical pinch to an axial grip of the bow."""
    from .cabinet_drawing import AXIS, THICK
    from .reference import blend

    s = env.scene
    A, B = yaw(s.angle), yaw(s.heading)
    right = next(a for a in env.arms if a.side == "right")
    left = next(a for a in env.arms if a.side == "left")
    reach, grab, bow, z = 97.0, 17.0, 49.5, 2.28
    depth = 25.2
    # Approach the ring at an angle in its plane to keep the wrist off the
    # floor for the entire quarter turn. The chamfered pads let the key sag.
    J = yaw(np.deg2rad(-12.0)) @ np.array(
        [[-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]]
    )
    G = Rotation.from_euler("x", -3.0, degrees=True).as_matrix() @ J
    turned = Rotation.from_euler("y", -90.7, degrees=True).as_matrix() @ G

    def world(x, y, z):
        return 0.001 * (s.origin + A @ [x, y, z + AXIS - 0.025])

    handoff = world(0.0, reach + grab, z - THICK / 2)
    p = 0.001 * (s.start + B @ [0.0, grab, z - s.start[2]])
    for sign in (1.0, -1.0):
        path = Path(env)
        path.side = "both"
        H = yaw(np.pi / 2 * sign)

        def go(arm, label, t, P=None, R=None, w=None):
            path.move(arm, label, t, P, R, w)

        try:
            go(right, "over", 1.55, p + [0, 0, 0.047], B @ H, 0.021)
            go(right, "pickup", 0.64, p)
            go(right, "pinch", 0.31, w=0.00645)
            go(right, "raise", 0.83, p + [0, 0, 0.104])
            go(
                right,
                "position",
                1.41,
                handoff,
                A @ Rotation.from_euler("x", 1.0, degrees=True).as_matrix() @ H,
            )
            go(right, "steady", 0.25)
            go(left, "reach", 1.57, world(0.0, reach + bow + 29.0, 0.0), A @ J, 0.021)
            go(left, "grip_bow", 0.55, world(0.0, reach + bow, 0.0))
            go(left, "transfer", 0.39, w=0.00176)
            go(right, "release", 0.32, w=0.022)
            go(right, "retract", 0.79, handoff + [-0.015, -0.038, 0.032])
            go(right, "clear", 0.84, handoff + [-0.038, -0.139, 0.046])
            go(left, "level", 0.39, world(0.0, reach + bow, -0.09), A @ G)
            go(left, "approach", 1.07, world(0.0, bow + 6.0, -0.09))
            go(left, "enter", 0.53, world(0.0, bow - 6.0, -0.09))
            go(left, "insert", 0.68, world(0.0, bow - depth, -0.09))
            go(left, "seat", 0.24)
            if fault == "insert":
                return path
            go(left, "turn", 2.34, world(0.09, bow - depth, 0.0), A @ turned)
            go(left, "hold", 0.19)
            if fault == "turn":
                return path
            hinge = np.array([-177.45, 1.8, 0.0])
            for t in range(1, 76):
                Y = yaw(np.deg2rad(14.0 * blend(t / 75.0)))
                x = hinge + Y @ ([0.09, bow - depth, 0.0] - hinge)
                go(left, "pull", 0.02, world(*x), A @ Y @ turned)
            go(left, "pause", 0.37)
            return path
        except ReachError:
            continue
    raise ReachError("No continuous right-to-left handover and opening arc")


def fasten_button(env, fault):
    """Spread the folded slit edge with two fingertips on a loose shirt."""

    s = env.scene
    if not s.draped:
        raise ReachError("This example starts from overlapping shirt fronts")
    x = env.d.body("facing").xpos.copy()
    A = yaw(s.yaw + s.spreads[1])

    def height(h):
        # Path converts this nominal 1.1 mm work-face offset to the installed pad.
        return np.r_[x[:2], 0.0] + 0.001 * A @ [0.0, 0.0, h + 1.1]

    def opening(half_spacing):
        return (2.0 * half_spacing - 5.0) * 0.001

    for arm in env.arms:
        for sign in (1.0, -1.0):
            U = A @ yaw(sign * np.pi / 2)
            path = Path(env)

            def go(label, t, h=None, w=None, M=None):
                path.move(
                    arm,
                    label,
                    t,
                    None if h is None else height(h),
                    M,
                    None if w is None else opening(w),
                )

            try:
                # First roll the placket down either side of the tilted button.
                go("over", 1.42, 39.0, 11.8, U)
                go("touch", 0.56, 10.38)
                go("press", 0.48, 6.6)
                go("hold", 0.15)
                go("lift", 0.23, 12.0)
                go("center", 0.23, 12.0, 4.0)
                if not fault:
                    # Move the pads out along the thick stitched edges while
                    # lowering them. Allow the cloth to relax under the rim.
                    go("grip", 0.26, 8.85)
                    go("spread", 0.45, 6.28, 12.4)
                    go("settle", 0.12)
                go("free", 0.41, 28.0)
                go("wait", 0.45)
                path.side = arm.side
                return path
            except ReachError:
                continue
    raise ReachError("No continuous approach to the shirt placket")


def open_box(env, fault):
    """Grip the printed key by its broad bow. Raise the lid by side friction."""
    from .lockbox import AXIS, FACE, HINGE
    from .reference import blend

    s = env.scene
    right = next(a for a in env.arms if a.side == "right")
    left = next(a for a in env.arms if a.side == "left")
    A = yaw(s.angle)
    key = env.d.body("bow")
    B = key.xmat.reshape(3, 3)

    def spin(t):
        return Rotation.from_euler("y", -t, degrees=True).as_matrix()

    # The key lies on the desk with a small pitch from the
    # raised ring. Approach it obliquely so the wrist can roll past the table.
    V = yaw(np.pi / 4) @ spin(-34.0)
    U = B @ V
    h = 2.0 * U[2, 2] + 5.0 * abs(U[2, 0]) + 21.6 * abs(U[2, 1]) + 0.15
    offset = np.array([0.0, 38.468, 0.724])
    offset[2] += (h - (1000.0 * key.xpos + B @ offset)[2]) / B[2, 2]
    p = key.xpos + 0.001 * (B @ offset)
    base = np.r_[s.center[:2], 0.0]

    def lock(depth, theta=90.0):
        W = spin(theta)
        # Small feed-forward correction for weight and pad deflection.
        sag = spin(theta - 90.0) @ [-0.68, -0.017, 0.076]
        return 0.001 * (
            base + A @ ([0.0, FACE - depth, AXIS] + W @ offset + sag)
        ), A @ W @ V

    path = Path(env)
    path.side = "both"

    def go(name, t, *args, arm=right, **kw):
        path.move(arm, name, t, *args, **kw)

    go("over", 1.54, p + [0, 0, 0.061], U, 0.043)
    go("down", 0.65, p)
    go("grasp", 0.37, jaw=0.031)
    go("lift", 0.8, p + [0, 0, 0.089])
    go("align", 1.56, *lock(-20.0))
    go("steady", 0.23)
    go("approach", 0.69, *lock(-2.0))
    go("insert", 0.78, *lock(10.145))
    go("seat", 0.19)
    if fault == "insert":
        return path
    for i in range(1, 81):
        go("turn", 0.02, *lock(10.145, 90.0 - 88.3 * blend(i / 80.0)))
    go("wait", 0.28)
    if fault == "turn":
        return path
    # Follow the side of the lid as it rotates. Keep mild lateral pressure
    # with the outside pad while the whole box rocks on the tabletop.
    hinge = np.asarray(HINGE)
    approach = spin(-34.0) @ yaw(-np.pi / 2)
    reach = -(approach @ [0.0, -2.79, -2.0])[0]

    def cover(deg, gap):
        Y = Rotation.from_euler("x", deg, degrees=True).as_matrix()
        pos = hinge + Y @ ([75.0 + reach + gap, 20.0, 71.0] - hinge)
        return 0.001 * (base + A @ pos), A @ Y @ approach @ np.diag([-1.0, -1.0, 1.0])

    T, H = cover(0.0, 8.0)
    go("second", 1.58, T + [0, 0, 0.027], H, 0.001, arm=left)
    go("contact", 0.51, T, H, arm=left)
    go("load", 0.32, *cover(0.0, -1.29), arm=left)
    go("check", 0.12, arm=left)
    for i in range(1, 105):
        t = i / 104.0
        u = blend(t)
        extra = 3.15 * u + 1.1 * 16.0 * t * t * (1.0 - t) ** 2
        go("open", 0.02, *cover(25.0 * u, -1.29 - extra), arm=left)
    go("hold", 0.43, arm=left)
    return path


PLANS = {
    ("life/lockbox", "ac"): open_box,
    ("life/shirt-button", "piper"): fasten_button,
    ("life/door-key", "ac"): open_cupboard,
    ("life/ear-tip", "piper"): fit_sleeve,
    ("life/bottle", "panda"): screw_bottle,
    ("life/change-refill", "piper"): replace_refill,
    ("life/refill", "piper"): insert_refill,
    ("life/remote", "piper"): load_cells,
    ("life/laptop-power", "piper"): connect_power,
    ("life/laptop-usbc", "piper"): connect_power,
    ("life/zip-bag", "piper"): seal,
    ("life/yellow-leaf", "piper"): pluck,
    ("life/keycap", "ac"): install_cap,
}


def prepare(env, fault):
    key = env.task.task, env.task.arm
    if key not in PLANS:
        raise ValueError(
            f"No privileged example for {key}. Use life views or life test."
        )
    if fault and fault not in FAULTS[key[0]]:
        raise ValueError(f"choose a fault from {FAULTS[key[0]]}")
    return PLANS[key](env, fault)
