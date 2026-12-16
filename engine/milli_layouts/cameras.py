"""The native camera set is independent of the arm used to control the tool."""
from dataclasses import replace
from gymnasium import spaces

from robot_views import AC_VIEWS, check_mounts, control_hand, wrist_for


def configure(task, env, views):
    """Keep all cameras unless replaying a historical active-only sensor profile."""
    if views not in ("active", "mounted"):
        raise ValueError("unknown view profile")
    p = env.protocol
    if not p.has_rgb or task.arm != "ac":
        return
    check_mounts(env, task.station)
    if p.cameras != AC_VIEWS:
        raise ValueError("AC-One must start with all three cameras")
    if views == "active" and control_hand(env) != "both":
        names = ("head", wrist_for(env))
        env.protocol = replace(p, cameras=names).validate()
        if hasattr(env, "servo"):
            env.servo.p = env.protocol
        full = env.observation_space["images"]
        env.observation_space["images"] = spaces.Dict({name: full[name] for name in names})
