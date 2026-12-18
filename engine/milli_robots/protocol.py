"""Public action, observation and timing contract for all registered robots."""
from dataclasses import dataclass


INTERFACE_VERSION = "milli.robot/1"
# Each clock divides the 2 kHz integration grid and the finer fixture grids.
CONTROL_HZ = (5, 10, 20, 25, 40, 50, 100, 200, 400, 500, 1000)
COMMANDS = ("joint", "pose_base", "delta_base", "delta_tool")
OBSERVATIONS = ("rgb", "rgb_proprio", "proprio", "state")


@dataclass(frozen=True)
class ProtocolSpec:
    observation: str = "rgb_proprio"
    command: str = "joint"
    start: str = "feed"
    cameras: tuple = ("head",)
    width: int = 320
    stride: int = 1
    samples: int = 4
    render_threads: int = 1
    language: str = "zh"
    hz: int = 20
    horizon: int = 130
    maximum_chunk: int = 12
    reward: str = "sparse"

    max_seconds = 15

    @property
    def has_rgb(self):
        return self.observation in ("rgb", "rgb_proprio")

    def validate(self):
        if self.observation not in OBSERVATIONS:
            raise ValueError("unsupported observation")
        if self.command not in COMMANDS:
            raise ValueError("unsupported command")
        if self.start not in ("feed", "handoff") or self.language not in ("zh", "en"):
            raise ValueError("invalid start or language")
        if self.reward not in ("sparse", "privileged_dense"):
            raise ValueError("invalid reward")
        sizes = (self.maximum_chunk, self.horizon, self.hz, self.width,
                 self.samples, self.stride, self.render_threads)
        if any(type(v) is not int for v in sizes):
            raise ValueError("integer protocol fields required")
        if self.hz not in CONTROL_HZ:
            raise ValueError(f"choose a policy rate in {CONTROL_HZ}")
        if not 1 <= self.maximum_chunk <= 64 or not 1 <= self.horizon <= self.hz*self.max_seconds:
            raise ValueError("invalid chunk or duration")
        if not 1 <= self.render_threads <= 64 or not 1 <= self.samples <= 512 or self.stride < 1:
            raise ValueError("invalid rendering budget")
        if self.has_rgb:
            if not self.cameras or len(set(self.cameras)) != len(self.cameras):
                raise ValueError("invalid camera list")
            if self.width % 16 or not 96 <= self.width <= 2048 or self.stride > self.horizon:
                raise ValueError("invalid image width or stride")
        elif self.cameras:
            raise ValueError("non-visual runs must set cameras=()")
        return self


class LongProtocol(ProtocolSpec):
    """Long mechanical cycles use the same commands and sensors."""
    max_seconds = 240


def protocol(start, cameras, seconds, *, views="mounted", hand="auto",
             hz=20, horizon=None, **options):
    """Bind the task duration and available cameras before allocating a scene."""
    if views not in ("mounted", "active"):
        raise ValueError("expected mounted or active views")
    if hand not in ("auto", "left", "right"):
        raise ValueError("expected auto, left or right hand")
    if type(hz) is not int or hz not in CONTROL_HZ:
        raise ValueError(f"choose a policy rate in {CONTROL_HZ}")
    limit = int(seconds*hz)
    if horizon is None:
        horizon = limit
    if type(horizon) is not int or not 1 <= horizon <= limit:
        raise ValueError("horizon outside task budget")
    visual = options.get("observation", "rgb_proprio") in ("rgb", "rgb_proprio")
    cls = LongProtocol if seconds > ProtocolSpec.max_seconds else ProtocolSpec
    return cls(start=start, cameras=tuple(cameras) if visual else (),
               hz=hz, horizon=horizon, **options).validate()
