"""Privileged engineering examples, never part of a policy observation or score.

Only joint commands enter the dynamics. Reference paths may use layout geometry
and inverse kinematics. A reachability estimate is not a task outcome.
"""
from math import pi, radians
import numpy as np
from scipy.spatial.transform import Rotation

from .motion import ReachError
from .roster import yaw


def blend(t):
    return t*t*t*(10.+t*(-15.+6.*t))


class Path:
    """Spline in Cartesian space. Retain continuous joint branches."""
    def __init__(self, d, arms, hz):
        self.hz = hz
        self.arms = arms
        self.q = [a.read(d) for a in arms]
        self.xyz = [a.pose(d) for a in arms]
        self.commands = []
        self.phases = []

    def move(self, arm, label, seconds, p=None, U=None, jaw=None):
        index = self.arms.index(arm)
        start, orient = self.xyz[index]
        if p is None:
            p = start
        if U is None:
            U = orient
        gap = self.q[index][-1]
        if jaw is None:
            jaw = gap
        omega = Rotation.from_matrix(U @ orient.T).as_rotvec()
        ticks = max(1, round(seconds*self.hz))
        for t in range(1, ticks+1):
            u = blend(t/ticks)
            q = self.q[index][:-1]
            if p is not start or U is not orient:
                R = Rotation.from_rotvec(omega*u).as_matrix() @ orient
                target = arm.solve(start+(p-start)*u, R, q)
                if np.max(np.abs(q-target)) > 4.6/self.hz:
                    raise ReachError("joint step too large during "+label)
                q = target
            self.q[index] = np.r_[q, gap+(jaw-gap)*u]
            self.commands.append(np.concatenate(self.q))
            self.phases.append(label)
        self.xyz[index] = (p, U)


def lens_path(scene, d, arms, hz=50, fault="", turn_bias=0., depth=.00021,
              grip=.052, twist=None, side=None):
    """Choose a low-travel feasible approach while leaving other wrists free."""
    p = np.array(scene.src)*.001
    b = np.array(scene.dst)*.001
    trials = []
    candidates = (0., -.35, .4, -.78, .82, -1.19, 1.28, -1.56, 1.57)
    for arm in arms:
        if side and arm.side != side:
            continue
        home = arm.read(d)[:-1]
        _, R = arm.pose(d)
        phi = np.arctan2(R[1, 0], R[0, 0])
        for roll in candidates if twist is None else (twist,):
            theta = scene.angle-scene.yaw
            lift = .022
            take = p + [0, 0, lift-.000025]
            end = b + [0, 0, lift-depth]
            aim = theta+(radians(17.) if fault == "misindex" else 0.)
            last = aim+radians((0. if fault == "unlocked" else 47.)+turn_bias)
            angle = phi+roll
            q, cost = home, .15*abs(roll)
            for spot, t in ((take+[0, 0, .050], 0.), (take, 0.), (take+[0, 0, .065], 0.),
                            (end+[0, 0, .026], aim), (end, aim), (end, last),
                            (end+[0, 0, .052], last)):
                try:
                    u = arm.solve(spot, yaw(angle+t), q)
                except ReachError:
                    break
                cost += np.linalg.norm(u-q)+.002/max(.004, np.minimum(u-arm.low, arm.high-u).min())
                q = u
            else:
                trials.append((cost, arm, take, end, angle, angle+aim, angle+last))
    for cost, arm, take, end, angle, aim, last in sorted(trials, key=lambda row: row[0]):
        try:
            o = Path(d, arms, hz)
            move = lambda *x, **kw: o.move(arm, *x, **kw)
            jaw = min(.068, arm.chain.gap_max)
            move("approach", 1.24, take+[0, 0, .05], yaw(angle), jaw)
            move("descend", .52, take)
            move("grasp", .35, jaw=grip)
            move("lift", .58, take+[0, 0, .065])
            move("carry", 1.25, end+[0, 0, .026], yaw(aim))
            move("index", .42, end+[0, 0, .008])
            move("insert", .42, end)
            move("rotate", 1.06, end, yaw(last))
            move("open", .36, jaw=jaw)
            move("retreat", .62, end+[0, 0, .063])
            move("settle", .34)
            o.side, o.approach = arm.side, angle
            return o
        except ReachError:
            continue
    raise ReachError("no continuous upright lift for this layout")


def pad_cloud(d, arm, opening=3.):
    """Surface points of both finger pads in the TCP frame at a given gap."""
    p, U = arm.pose(d)
    m = arm.m
    points = []
    for b in arm.pads:
        for g in np.where((m.geom_bodyid == b) & (m.geom_group == 3))[0]:
            k = m.geom_dataid[g]
            if k >= 0:
                v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k]+m.mesh_vertnum[k]]
            else:
                v = np.array([[x,y,z] for x in (-1,1) for y in (-1,1)
                              for z in (-1,1)])*m.geom_size[g]
            z = (v@d.geom_xmat[g].reshape(3,3).T+d.geom_xpos[g]-p)@U*1e3
            points.extend(z)
    pts = np.array(points)
    gap = arm.read(d)[-1]*1000.
    pts[:,1] -= np.sign(pts[:,1])*(gap-opening)*.5
    return pts


# Pinch width and release clearance reflect the different finger shapes.
# Parameters give a feasible first guess, not joint trajectories or poses.
# Nominal roll, tilt (degrees), TCP shift, width, release height (mm).
_GRASPS = {
    "ac": ((66., 15., -2.62, 15.25, 9.), (88., 15., -2.62, 15.25, 7.8)),
    "tianji": ((66., 8., 6.13, 14.7, 8.), (88., 15., 6.13, 14.7, 7.8)),
    "piper": ((88., 15., -3.52, 15.3, 13.2),)*2,
    "dual_piper": ((88., 15., -3.52, 15.3, 13.2),)*2,
    "l5": ((88., 15., -3.52, 15.3, 10.8),)*2,
    "panda": ((88., 15., .2, 14.8, 17.8),)*2,
}


def bud_path(scene, d, arms, hz=50, fault="", *, platform):
    """Pinch relative to each settled bulb. Release above the two contacts."""
    from .buds_shape import HEAD, mirror, DECK, HINGE, CASE_H, OPEN
    path = Path(d, arms, hz)
    park = {a.side: a.pose(d) for a in arms}
    for i, k in enumerate("LR"):
        arm = arms[i % len(arms)]
        start, orient = park[arm.side]
        sg = 1 if i == 0 else -1
        phi = np.arctan2(orient[1, 0], orient[0, 0])
        target = "LR"[1-i] if fault == "swapped" else k
        bud = d.body("bud_"+k)
        R = bud.xmat.reshape(3, 3).copy()
        roll, tilt, offset, pinch, leave = _GRASPS[platform][i]

        def carry(turn):
            stage = Path(d, arms, hz)
            stage.q, stage.xyz = list(path.q), list(path.xyz)

            def move(*args, **kw):
                stage.move(arm, *args, **kw)

            grip_frame = Rotation.from_euler('y', -tilt, degrees=True).as_matrix()@yaw(phi+radians(turn))
            grip = mirror(HEAD, sg)+offset*grip_frame[:, 2]
            take = bud.xpos.copy()+R@grip*.001
            end = (scene.dst[target]+yaw(scene.angle)@grip)*.001
            U, V = R@grip_frame, yaw(scene.angle)@grip_frame
            move(k+"_reach", 1.4, take+[0, 0, .059], U, .025)
            move(k+"_tangent", .27, take+U[:, 2]*.023, jaw=.024)
            move(k+"_lower", .41, take)
            move(k+"_grasp", .34, jaw=pinch*.001)
            move(k+"_lift", .58, take+[0, 0, .056])
            move(k+"_align", .98, end+[0, 0, .045], V)
            move(k+"_entry", .49, end+[0, 0, .0215])
            move(k+"_seat", .55, end+[0, 0, leave*.001])
            move(k+"_let_go", .29, jaw=.0189)
            move(k+"_clear", .53, end+[0, 0, .056])
            move(k+"_back", 1.42, start, orient, .042)
            return stage

        # Try alternate branches if the wrist cannot follow a continuous
        # reach, carry and return path for this layout. No physics retries.
        for turn in (sg*roll, sg*(roll-180.), sg*(roll-9.), sg*(roll+8.), -sg*roll):
            try:
                stage = carry(turn)
            except ReachError:
                continue
            path.q, path.xyz = stage.q, stage.xyz
            path.commands.extend(stage.commands)
            path.phases.extend(stage.phases)
            break
        else:
            raise ReachError("no continuous grasp and return for "+k)

    if fault not in ("open", "swapped"):
        trials = []
        for arm in arms:
            offset = 1.8 if arm.side == "left" else -1.8
            orient = park[arm.side][1]
            phi = np.arctan2(orient[1, 0], orient[0, 0])
            U = yaw(phi+scene.angle)
            origin = scene.center*.001
            def point(x, z):
                return origin + yaw(scene.angle) @ (np.array([x, offset, z])*.001)
            # A fingertip follows a fixed patch on the outside of the cap.
            # Its height follows the hinge. A straight horizontal push wedges
            # the case against the mount instead of letting it rotate.
            cloud = pad_cloud(d, arm)@yaw(phi).T
            cloud = cloud[cloud[:, 2] < 17.]
            toe = cloud[(cloud @ [.69, 0., .724]).argmin()]
            diff = cloud[:, (0, 2)]-toe[[0,2]]
            radius = 10.79
            def surface(theta):
                c, sn = np.cos(theta), np.sin(theta)
                centre = np.array([HINGE, DECK]) + np.array([[c, sn],[-sn,c]])@[
                    -HINGE, CASE_H-DECK-radius]
                beta = theta-radians(36.)
                n = np.array([np.sin(beta), np.cos(beta)])
                transverse = diff[:, 0]*n[1]-diff[:, 1]*n[0]
                along = np.sqrt(np.maximum(0., radius**2-transverse**2))-diff@n
                r = along[np.abs(transverse) < radius].max()
                return centre+(r-.030)*n-toe[[0,2]]
            x0, z0 = surface(OPEN)
            last = radians(47.)
            x1, z1 = surface(last)
            steps = [("lid_reach", 1.32, point(x0+18., 92.)),
                     ("lid_lower", .49, point(x0+7., z0+2.4)),
                     ("lid_push", .33, point(x0, z0))]
            for j in range(1, hz+1):
                angle = OPEN+(last-OPEN)*blend(j/hz)
                steps.append(("lid_press", 1./hz, point(*surface(angle))))
            steps.extend([("lid_clear", .53, point(x1+1., z1+33.)),
                          ("lid_release", .54, point(-26., 104.))])
            q = arm.read(d)[:-1]
            try:
                for _, _, p in steps:
                    q = arm.solve(p, U, q)
            except ReachError:
                continue
            trials.append((arm, U, steps))
        if not trials:
            raise ReachError("lid approach unavailable")
        arm, U, steps = trials[0]
        for label, duration, p in steps:
            path.move(arm, label, duration, p, U, .003)
        path.move(arm, "settle", .38)
    path.side = "+".join(a.side for a in arms)
    return path


def binder_path(scene, d, arms, hz=50, fault="", dx=0., dy=0., lag=0., grip=.0108):
    """The right arm carries the divider. A free arm presses the common hoop rail."""
    path = Path(d, arms, hz)
    arm = arms[-1]
    home, orient = arm.pose(d)
    phi = np.arctan2(orient[1, 0], orient[0, 0])
    outer = np.array([0., -scene.layout["clip"], 4.85])
    take = (scene.src+yaw(scene.heading) @ outer)*.001
    start = yaw(phi+scene.heading)
    target = scene.angle+(radians(3.8) if fault == "skew" else 0.)
    turn = yaw(phi+target)
    drop = (scene.dst+yaw(target) @ outer+yaw(scene.angle) @ np.array([dx, dy, lag]))*.001
    move = lambda *a, **kw: path.move(arm, *a, **kw)
    move("approach", 1.35, take+[0, 0, .052], start, .024)
    move("pinch", .58, take)
    move("clamp", .34, jaw=grip)
    move("lift", .62, take+[0, 0, .044])
    move("align", .89, drop+[0, 0, .043], turn)
    move("prepare", .36, drop+[0, 0, .025])
    move("thread", .70, drop+[0, 0, .020 if fault == "skew" else .00036])
    move("unclamp", .34, jaw=.028)
    move("clear", .53, drop+[0, 0, .060])
    move("park", 1.36, home, orient, .044)
    if fault not in ("open", "skew"):
        closer = arms[0]
        _, U = closer.pose(d)
        phi = np.arctan2(U[1, 0], U[0, 0])
        turn = yaw(phi+scene.angle)
        def pos(y, z):
            return (scene.base+yaw(scene.angle) @ np.array([-16., y, z]))*.001
        move = lambda *a, **kw: path.move(closer, *a, **kw)
        move("prepare_ring", 1.22, pos(51., 69.), turn, .002)
        move("reach_ring", .55, pos(48., 17.))
        move("over_center", .52, pos(10., 25.))
        move("withdraw", .39, pos(44., 35.))
        move("clear_ring", .53, pos(59., 92.))
    move("settle", .28)
    path.side = "+".join(a.side for a in arms)
    return path


def stapler_path(scene, d, arms, hz=50, fault="", grip=.0121):
    arm = arms[-1]
    home, orient = arm.pose(d)
    phi = np.arctan2(orient[1, 0], orient[0, 0])
    take = scene.src*.001+[0., 0., .00367]
    target = scene.dst*.001+[0., 0., .00771]
    if fault == "edge":
        target += yaw(scene.angle) @ [.0035, 0., 0.]
    # The projecting wrist and the raised cover can compete for the same space.
    # Test both rotations against this episode's actual cover before choosing.
    import mujoco as mj
    candidates = []
    model = arm.m
    test = mj.MjData(model)
    base = model.body(arm.chain.wrist).id
    ids = [i for i in range(model.ngeom)
           if model.geom_bodyid[i] in (base, *arm.pads) and model.geom_contype[i] != 0]
    lid = model.geom("cover/hood").id
    for hand in (-1., 1.):
        path = Path(d, arms, hz)
        grasp = yaw(phi+hand*pi/2+scene.heading)
        turn = yaw(phi+hand*pi/2+scene.angle)
        move = lambda *a, **kw: path.move(arm, *a, **kw)
        try:
            move("pickup", 1.72, take+[0, 0, .043], grasp, .024)
            move("approach", .52, take)
            move("grasp", .35, jaw=grip)
            move("lift", .56, take+[0, 0, .058])
            move("transfer", .96, target+[0, 0, .033], turn)
            move("lower", .48, target+[0, 0, .007])
            move("seat", .32, target)
            move("release", .30, jaw=.025)
            move("withdraw", .62, target+[0, 0, .043])
            move("standby", 1.65, home, orient, .044)
        except ReachError:
            continue
        clearance = .095
        test.qpos[:] = d.qpos
        for tick, phase in enumerate(path.phases):
            if phase not in ("lower", "seat", "release", "withdraw") or tick % 3:
                continue
            u = path.commands[tick][-arm.chain.n-1:]
            arm.target(test, u[:-1], u[-1], reset=True)
            mj.mj_fwdPosition(model, test)
            clearance = min(clearance, min(mj.mj_geomDistance(model, test, int(i), lid,
                                                             .095, None) for i in ids))
        if clearance >= .0008:
            candidates.append((clearance, path))
    if not candidates:
        raise ReachError("no continuous staple approach clear of the cover")
    path = max(candidates, key=lambda p: p[0])[1]
    if fault not in ("open", "edge"):
        closer = arms[0]
        _, U = closer.pose(d)
        phi = np.arctan2(U[1, 0], U[0, 0])
        turn = yaw(phi+scene.angle)
        def pos(y, z):
            return (scene.center+yaw(scene.angle) @ np.array([0., y, z]))*.001
        move = lambda *a, **kw: path.move(closer, *a, **kw)
        move("cover_reach", 1.21, pos(132., 102.), turn, .003)
        move("cover_contact", .43, pos(116., 91.))
        move("push", .72, pos(55., 102.))
        move("pivot", .66, pos(-6., 94.))
        move("feed", .64, pos(-21., 45.))
        move("seat_cover", .32, pos(-21., 44.8))
        move("retreat", .65, pos(-21., 88.))
    move("settle", .39)
    path.side = "+".join(a.side for a in arms)
    return path


def zipper_path(scene, d, arms, hz=50, fault=""):
    """Feed the bottom pin with a fabric pinch, then catch and pull the raised tab."""
    from .zipper import GRIP, TAB, LIMIT
    first, last = arms[-1], arms[-1]
    path = Path(d, arms, hz)
    local = yaw(scene.angle)
    world = lambda p: (scene.center+local @ p)*.001
    p0, U0 = first.pose(d)
    phi = np.arctan2(U0[1, 0], U0[0, 0])
    A = yaw(phi+scene.angle)
    if fault != "unseated":
        move = lambda *a, **kw: path.move(first, *a, **kw)
        point = np.array(GRIP)
        grab = world(point+scene.shift)
        move("reach_tape", 1.3, grab+[0, 0, .047], A, .024)
        move("pinch_tape", .57, grab)
        move("grasp_fold", .33, jaw=.0108)
        move("position_pin", .58, world(point+[0., scene.shift[1], 0.]))
        move("feed_pin", .72, world(point+[0., -.05, 0.]))
        move("let_go", .30, jaw=.022)
        move("lift_hand", .53, world(point+[0., 0., 61.]))
    for hand in (-1., 1.):
        test = Path(d, arms, hz)
        test.q = [x.copy() for x in path.q]
        test.xyz = list(path.xyz)
        move = lambda *a, **kw: test.move(last, *a, **kw)
        A = yaw(phi+scene.angle+hand*pi*.5)
        grab = world(np.array(TAB))
        finish = world(np.array(TAB)+[0., LIMIT*(.58 if fault == "short" else 1.), 0.])
        try:
            move("reach_slider", 1.43, grab+[0, 0, .046], A, .021)
            move("lower", .49, grab)
            move("grasp_tab", .32, jaw=.0098)
            move("pull", 1.83, finish)
            move("release", .35, jaw=.025)
            move("retreat", .71, finish+[0, 0, .061])
            move("settle", .36)
        except ReachError:
            continue
        path.commands.extend(test.commands)
        path.phases.extend(test.phases)
        path.side = last.side
        return path
    raise ReachError("no continuous grip for slider")


def filter_path(scene, d, arms, hz=50, fault="", grip=.0094, height=-.00012):
    from .laundry import GRIP, PIVOT
    path = Path(d, arms, hz)
    arm = arms[-1]
    move = lambda *a, **kw: path.move(arm, *a, **kw)
    _, U = arm.pose(d)
    phi = np.arctan2(U[1, 0], U[0, 0])
    take = (scene.src+GRIP)*.001
    A = yaw(phi+scene.heading)
    mount = yaw(scene.angle)
    def target(tilt, dy, dz):
        R = Rotation.from_euler("x", tilt, degrees=True).as_matrix()
        p = PIVOT+R @ np.subtract(GRIP, PIVOT)+[0., dy, dz]
        return (scene.center+mount @ p)*.001, mount @ R @ yaw(phi)
    move("approach", 1.31, take+[0, 0, .062], A, .023)
    move("reach_handle", .64, take)
    move("grip_handle", .34, jaw=grip)
    move("lift_filter", .67, take+[0, 0, .055])
    move("tilt", 1.39, *target(11., 8., 24.))
    move("lower_toes", .59, *target(11., 8., .84))
    move("under_lips", .47, *target(11., 7.4 if fault == "miss" else .04, .84))
    if fault == "miss":
        move("no_engagement", .35, *target(6., 7.4, 2.3))
    else:
        for i in range(1, 15):
            r = blend(i/14.)
            move("seat", .052, *target(11.*(1.-r), .04*(1.-r), .84*(1.-r)+height*1000*r))
    move("release", .30, jaw=.024)
    move("withdraw", .77, *target(0., 0., 52.))
    move("settle", .36)
    path.side = arm.side
    return path


def example(env, fault=""):
    """Construct an evaluator-side joint example for a prepared layout."""
    from . import TASKS
    case = env.task
    if case.task not in TASKS:
        raise ValueError("Reference demonstrations exist only for the original six. Use life test with an agent.")
    if env.protocol.command != "joint" or env.protocol.hz != 50:
        raise ValueError("reference examples use 50 Hz joint commands")
    if fault and fault not in case.faults:
        raise ValueError(f"choose a fault from {case.faults}")
    if not env._pending:
        raise RuntimeError("prepare the layout before requesting a reference path")
    label = TASKS[case.task][1]
    kw = {"platform": case.arm} if label == "bud_path" else {}
    plan = globals()[label](env.scene, env.d, env.arms, hz=50, fault=fault, **kw)
    if len(plan.commands) > env.protocol.horizon:
        raise ValueError("horizon too short for this demonstration")
    if not all(env.action_space.contains(x) for x in plan.commands):
        raise ValueError("reference commands outside actuator range")
    return plan
