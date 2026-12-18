"""Assembly benches with coupled parts and asymmetric tools.

Keep mating surfaces, material, spring, pitch and metrology tolerances unchanged.
Change the base transform and the placement of stock *relative* to the fixture.
"""
from dataclasses import replace
from inspect import unwrap

import numpy as np

from precisionbench import TASKS
from precisionbench.description import sized

from engine.milli_robots.motion import ReachError
from .sampling import Infeasible, check_head, pose, vec


def xy(point, x, y):
    return (float(x), float(y), point[2])


def arrange(c, draw, task):
    r = draw.rng()
    u = r.uniform
    station = draw.station
    if station == 6:  # Ribbon and flip-lock connector on a shared pallet.
        from flexlock.staging import rest
        from usbbay.bimanual import dual
        # 6.50 mm ribbon between guides at +/-3.493 mm. Leave a gap
        # on both sides, translating the entire feed deck with the root.
        c = replace(c, X=u(310, 384), Y=u(-46, 40), angle=u(-113, -77),
                    root=u(-32, -17), bias=u(-.16, .16))
        start, gap, right = c.start()
        v = rest(c)
        for left, width, fork in ((v[:3], v[3], v[4:]), (start, gap, right),
                                  (c.source, gap, [-4., 0., 2.]),
                                  ([1.5, 0., c.source[2]], gap, [-4., 0., 2.])):
            q = np.r_[c.left(left, width), c.right(fork)]
            lo, hi = dual.actuator_ctrlrange.T
            if (q < lo).any() or (q > hi).any():
                raise Infeasible("tool_limits")
        return c
    if station == 7:  # M.2 source rests on two rails parallel to the socket.
        return replace(c, X=u(377, 462), Y=u(-10, 87), yaw=u(56, 94),
                       source=xy(c.source, u(-32, 7), u(37, 69)))
    if station == 8:  # Mirrored tool mounting, matched to the approach side.
        right = bool(r.integers(2))
        return replace(c, X=u(398, 476), Y=u(-55, 55),
                       yaw=u(35, 73) * (1 if right else -1),
                       hand="R" if right else "L", idle=(260, 229 if right else -229, 152, 0),
                       source=xy(c.source, u(-155, -115), u(-23, 38)), bay=u(-12, 12))
    if station == 9:
        forward = bool(r.integers(2))
        return replace(c, X=u(380, 435) if forward else u(310, 380),
                       Y=u(-37, 37), yaw=u(71, 109),
                       pick=xy(c.pick, u(80, 108), u(24, 62) * (1 if forward else -1)))
    if station == 10:
        return replace(c, X=u(392, 466), Y=u(-35, 48), yaw=u(74, 106),
                       cradle=xy(c.cradle, u(93, 121), u(0, 44)),
                       shelf=xy(c.shelf, u(-118, -90), u(-4, 40)))
    if station == 11:
        if task.number == 20:
            from pistongland.curved import Curved
            c = Curved()
        c = replace(c, X=u(387, 459), Y=u(-30, 42), yaw=u(73, 105),
                    feed_pitch=u(82, 112), feed_back=u(-23, 25))
        if task.number == 20:
            from pistongland.offset import errors
            # Move only the mandrel. The feeder and parked tool stay put.
            delta = errors("r070", draw.seed)
            at = c.world(delta)
            c = replace(c, X=at[0], Y=at[1], feed_pitch=c.feed_pitch - delta[0],
                        feed_back=c.feed_back - delta[1], parked=tuple(c.parked - delta))
        return c
    if station == 12:
        return replace(c, X=u(368, 432), Y=u(-40, 40), yaw=u(74, 106),
                       stage=xy(c.stage, u(84, 114), u(-19, 21)),
                       parked=xy(c.parked, u(-114, -84), u(-18, 22)))
    if station == 13:
        return replace(c, X=u(345, 415), Y=u(-44, 34), yaw=u(74, 106),
                       origin=xy(c.origin, u(-164, -140), u(-54, -30)),
                       row=u(30, 54), gate1=u(-31.5, -17.5), spacing=u(26, 36.5))
    if station == 14:
        return replace(c, X=u(335, 411), Y=u(-22, 54), yaw=u(80, 114),
                       tray=xy(c.tray, u(93, 115), u(-24, 10)), pitch=u(38, 45),
                       stage=xy(c.stage, u(-36, -20), u(-8, 12)))
    if station == 15:
        stage_x = u(-53, -23)
        return replace(c, X=u(333, 405), Y=u(-30, 46), yaw=u(70, 104),
                       tray=xy(c.tray, u(max(70, stage_x + 111), 101), u(-36, 24)),
                       stage=xy(c.stage, stage_x, u(-25, 35)))
    raise ValueError("no fixture family")


def locations(c, task, draw):
    """World coordinates in mm, never sent to an agent."""
    i = draw.station
    if i in (6, 7):
        return c.world(c.source), c.at, {}
    if i == 8:
        return c.world(c.pickup), c.world([0, c.bay, 0]), dict(hand=c.hand)
    if i == 9:
        from springwire.station import assignment
        slot = assignment(draw.seed, "sample")
        return c.world(c.source), c.world([0, slot * c.pitch, 0]), dict(slot=slot)
    if i == 10:
        return c.world(c.pickup), c.world(c.hub), dict(ring_mm=vec(c.world(c.ring_source)))
    if i == 11:
        return c.world(c.pickup), c.at, dict(offset_mm=.7 if task.number == 20 else 0.)
    if i == 12:
        return c.world(c.stage), c.at, dict(retainer_mm=vec(c.world(c.parked)))
    if i == 13:
        return c.world(c.boot), c.world(c.terminal), dict(
            gates_mm=[vec(c.world(p)) for p in c.gates], feeder_mm=vec(c.world(c.feeder)))
    if i == 14:
        return c.world(c.initial_slide(c.target_slot)), c.world(c.target), dict(
            serial=int(c.serials[c.target_slot]), tray_pitch_mm=round(float(c.pitch), 6))
    return c.world(c.initial), c.world(c.target), {}


def check_reach(env, station):
    """Unloaded IK probes only. Never move either simulated hand here."""
    from springwire.layout import Arms

    a, c = env.a, env.c
    margins = []
    if station == 7:
        start = c.start()
        a.control(start)
        a.control(np.r_[c.source, start[3:]])
        a.control(np.r_[0., 0., .2, start[3:]])
    elif station == 8:
        a.control(c.start)
        a.control(np.r_[c.pickup, 0., 19.])
        a.control(np.r_[0., c.bay, .2, 0., 19.])
    elif station == 9:
        from springwire.layout import points
        arms = Arms()
        margins = [arms.route(c, i, points(c, i)) for i in range(2)]
    elif station == 10:
        from spindlering.layout import limits
        margins = [limits(c, Arms())[0]]
    elif station == 11:
        from pistongland.arm import reachable
        margins = reachable(c)
    elif station == 12:
        from opticalseat.reach import reach
        arms = Arms()
        margins = [reach(arms, c, i)[0] for i in range(2)]
    elif station in (13, 14):
        if station == 13:
            from wirepath.layout import margin
        else:
            from microstage.layout import margin
        arms = Arms()
        margins = [margin(arms, c, i) for i in range(2)]
    elif station == 15:
        from datumplate.layout import Frame, pts
        arms = Arms()
        margins = [arms.route(Frame(c), i, pts(c, i)) for i in range(2)]
    if margins and min(margins) <= 0:
        raise Infeasible("tool_reach")


def build(task, draw, settings):
    cls = unwrap(TASKS[task.task])

    class Placed(cls):
        def design(self, seed):
            return arrange(super().design(draw.seed), draw, task)

        def _config(self, seed):
            return arrange(super()._config(draw.seed), draw, task)

        def assemble(self, c):
            if task.number == 20:
                # The fixed offset case forces encoders for its one
                # original feeder. Here the feeder itself has a new location.
                from precisionbench.curved import Transfer
                return Transfer.assemble(self, c)
            return super().assemble(c)

    opts = dict(layout="r070" if task.number == 20 else "jitter")
    if draw.station == 9:
        opts["choice"] = "sample"
    env = None
    try:
        env = sized(Placed)(task.protocol(settings), **opts)
        c = env.c
        source, target, details = locations(c, task, draw)
        check_head(source, target)
        angle = c.angle if draw.station == 6 else c.yaw
        check_reach(env, draw.station)
        summary = pose(source, target, angle, **details)
    except (ArithmeticError, ValueError) as exc:
        if env is not None:
            env.close()
        if isinstance(exc, ReachError):
            raise Infeasible("tool_reach") from exc
        reason = exc.args[0] if exc.args else ""
        if isinstance(reason, tuple):
            reason = reason[0]
        if reason in ("unreachable target", "outside reach", "limits", "initial contact or overlap",
                      "out of bounds", "servo range", "initial contact", "initial collision"):
            raise Infeasible("tool_reach" if "contact" not in str(exc) else "initial_contact") from exc
        raise
    except Exception:
        if env is not None:
            env.close()
        raise
    return env, summary
