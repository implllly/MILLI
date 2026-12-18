"""Public sensor and command mapping shared by both directions."""
import numpy as np

VIEWS = ("head", "left_wrist", "right_wrist")
FPS = 30
HZ = 50
TASK = "industrial.rj45.port5/v1"


def check(port):
    if (port.task, port.arm, port.profile, port.action) != (TASK, "ac", "rgb_proprio", "joint"):
        raise ValueError("Expected AC-One RJ45 with RGB, proprioception and joint control")
    if set(port.cameras) != set(VIEWS) or len(port.low) != 7 or port.control_hand not in ("left", "right"):
        raise ValueError("Expected all three mounted views and one active AC-One hand")


def encode(obs, hand, park):
    def arm(q, fingers):
        return np.r_[q, .1 - 3.5 * np.mean(fingers) / .044]

    active = arm(obs["q"], obs["finger_q"])
    idle = arm(park[:6], park[6:8])
    state = np.concatenate((active, idle) if hand == "left" else (idle, active)).astype(np.float32)
    if state.shape != (14,) or not np.isfinite(state).all():
        raise ValueError("Invalid AC-One state")
    return dict(state=state, **{name: obs["images"][name] for name in VIEWS})


def active_targets(raw, port):
    raw = np.asarray(raw, dtype=np.float64)
    if raw.ndim != 2 or raw.shape[1] != 14 or not np.isfinite(raw).all():
        raise ValueError("Expected finite 14-D absolute motor targets")
    columns = {"left": slice(0, 7), "right": slice(7, 14)}[port.control_hand]
    targets = raw[:, columns].copy()
    targets[:, 6] = (.1 - targets[:, 6]) * (.088 / 3.5)
    return targets


def resample(raw, port, steps):
    from scipy.interpolate import PchipInterpolator
    targets = active_targets(raw, port)
    # Row zero corresponds to the observation. MILLI reaches each target at tick end.
    times = np.arange(1, steps + 1) * FPS / port.hz
    if times[-1] > len(targets) - 1:
        raise ValueError("ACT prediction too short for the requested MILLI chunk")
    commands = PchipInterpolator(np.arange(len(targets)), targets, extrapolate=False)(times)
    clipped = np.clip(commands, port.low, port.high)
    return clipped, int(np.count_nonzero(commands != clipped))
