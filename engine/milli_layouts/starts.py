"""Set the initial encoder posture before the first public sensor exposure."""
import mujoco as mj
import numpy as np

from .sampling import Infeasible


def standby(t, env, d):
    """Arm joints do not depend on the layout. Respect each mounted tool."""
    a = env.a
    m = a.m
    if t.arm == "ac":
        from usbbay.bimanual import solve

        for off in range(0, m.nu, 8):
            side = {"left_j1": "L", "right_j1": "R"}[m.joint(off).name]
            xyz = [276, 221 if side == "L" else -221, 190]
            q = solve(xyz, side, 0.0, 26.0)
            d.qpos[off:off+6] = d.ctrl[off:off+6] = q[:6]
            # The pin magazine can be grasped along either axis. Do not
            # encode that choice in the opening of the waiting gripper.
            if t.station in (1, 2, 3, 4, 5, 8):
                mm = 10.3 if t.station == 5 else 26.
                d.qpos[off+6:off+8] = d.ctrl[off+6:off+8] = mm * .0005
    else:
        r = a.r
        gap = 12.02 if t.station == 5 else 26.
        d.qpos[:r.n+2] = r.joints(r.home, gap)
        r.command(d, r.home, gap)
    if np.any(d.ctrl < m.actuator_ctrlrange[:, 0]) or np.any(d.ctrl > m.actuator_ctrlrange[:, 1]):
        raise ArithmeticError("rest posture exceeds drive limits")
    mj.mj_forward(m, d)
    if d.ncon:
        raise Infeasible("home_contact")


def set_start(t, env, posture):
    m, d = env.a.m, env.a.d
    if t.start != "feed" or d.time != 0.0:
        raise RuntimeError("a held or moving assembly must not be repositioned")
    # Both postures pass exactly the same checks, so changing the posture
    # never changes the accepted draw. No integration or trajectory prefix.
    if t.station == 6:
        env.a.setpair(*env.c.start())
    elif t.station == 7:
        env.a.place(env.c.start())
    elif t.station == 8:
        env.a.place(env.c.start)
    if d.ncon:
        raise Infeasible("ready_contact")
    if posture == "ready":
        scratch = mj.MjData(m)
        scratch.qpos[:] = d.qpos
        scratch.ctrl[:] = d.ctrl
        standby(t, env, scratch)
    else:
        standby(t, env, d)
        if t.station == 1:
            # Ethernet also caches commanded targets in its public servo.
            s = env.s
            s.q = d.qpos[:env.n].copy()
            xyz, wrist = env._world(s.q)
            env._align_log(xyz, wrist, s.r.gap(d))
            s.seq.clear()
            s.observe("reset")
    if hasattr(env, "start_info"):
        env.start_pose = env.start_info()


def initial_observation(t, env, seed, posture):
    if posture == "handoff":
        return env.reset(seed=seed)

    # v1.2 backends end reset with one _observe() call. Bind the pre-exposure
    # hook to this private instance for that call only. Do not modify the class
    # or let the renderer see the geometric preflight pose.
    observe = env._observe
    if "_observe" in vars(env):
        raise RuntimeError("unexpected observation adapter")
    called = False

    def expose():
        nonlocal called
        if called or env.idx or env.cache:
            raise RuntimeError("unexpected exposure during reset")
        called = True
        set_start(t, env, posture)
        return observe()

    env._observe = expose
    try:
        result = env.reset(seed=seed)
        if not called:
            raise RuntimeError("missing reset exposure")
        return result
    finally:
        del env._observe
