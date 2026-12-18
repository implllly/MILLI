"""MILLI policy factory. Keep PyTorch and LeRobot out of the simulator."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import sys

from .ac_one import check, encode, resample
from .wire import worker


def make(port):
    from ac_compare.front import PARK

    check(port)
    python = os.environ["MILLI_LEROBOT_PYTHON"]
    checkpoint = Path(os.environ["MILLI_ACT_CHECKPOINT"])
    if not checkpoint.is_absolute() or not (checkpoint / "config.json").is_file():
        raise ValueError("MILLI_ACT_CHECKPOINT must be an absolute pretrained_model directory")
    root = Path(__file__).resolve().parents[1]
    infer = None
    tick = 0

    @contextmanager
    def session():
        nonlocal infer, tick
        tick = 0
        with worker(python, root, "milli_lerobot.infer", str(checkpoint)) as infer:
            yield

    def act(obs):
        nonlocal tick
        if abs(float(obs["time_s"][0] - obs["exposure_s"][0])) > 1e-5:
            raise ValueError("Stale exposure. Match stride to chunk or set stride=1.")
        raw = infer(**encode(obs, port.control_hand, PARK))["actions"]
        actions, count = resample(raw, port, min(port.chunk, port.horizon - tick))
        print(json.dumps(dict(tick=tick, hand=port.control_hand, clipped=count,
                              steps=len(actions))), file=sys.stderr, flush=True)
        tick += len(actions)
        return actions

    act.milli_episode = session
    return act
