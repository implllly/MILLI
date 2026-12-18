"""Gymnasium registration for the stock LeRobot 0.4.4 evaluator."""
from dataclasses import dataclass
import os
from pathlib import Path

import gymnasium as gym
from gymnasium import spaces
import numpy as np
from lerobot.configs.types import FeatureType, PolicyFeature
from lerobot.envs.configs import EnvConfig

from .ac_one import VIEWS, FPS, HZ
from .wire import worker

ROOT = Path(__file__).resolve().parents[1]
SHAPE = (480, 640, 3)


@EnvConfig.register_subclass("milli")
@dataclass
class MilliConfig(EnvConfig):
    task: str = "rj45"
    fps: int = FPS
    episode_length: int = 450
    stride: int = 1
    render_threads: int = 2
    samples: int = 2

    def __post_init__(self):
        if self.fps != FPS or self.task != "rj45":
            raise ValueError("This adapter implements only AC-One rj45 at 30 FPS")
        self.features = {"action": PolicyFeature(FeatureType.ACTION, (14,)),
                         "agent_pos": PolicyFeature(FeatureType.STATE, (14,))}
        self.features_map = {"action": "action", "agent_pos": "observation.state"}
        for name in VIEWS:
            self.features[f"pixels/{name}"] = PolicyFeature(FeatureType.VISUAL, SHAPE)
            self.features_map[f"pixels/{name}"] = f"observation.images.{name}"

    @property
    def gym_kwargs(self):
        return dict(episode_length=self.episode_length, stride=self.stride,
                    render_threads=self.render_threads, samples=self.samples)


class RJ45(gym.Env):
    metadata = {"render_modes": ["rgb_array"], "render_fps": FPS}
    render_mode = "rgb_array"
    task = "rj45"

    def __init__(self, episode_length=450, stride=1, render_threads=2, samples=2):
        if not 1 <= episode_length <= 450 or not 1 <= stride <= round(episode_length * HZ / FPS):
            raise ValueError("Invalid episode length or camera stride")
        self._max_episode_steps = episode_length
        self.action_space = spaces.Box(-np.inf, np.inf, (14,), np.float32)
        self.observation_space = spaces.Dict({
            "agent_pos": spaces.Box(-np.inf, np.inf, (14,), np.float32),
            "pixels": spaces.Dict({name: spaces.Box(0, 255, SHAPE, np.uint8) for name in VIEWS})})
        python = ROOT / ".venv" / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
        args = map(str, (episode_length, stride, render_threads, samples))
        self._worker = worker(python, ROOT, "milli_lerobot.sim", *args)
        self._request = None
        self._done = True
        self.task_description = ""

    def _observation(self, data):
        self._head = data["head"]
        return {"pixels": {k: data[k] for k in VIEWS}, "agent_pos": data["state"]}

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        if self._request is None:
            self._request = self._worker.__enter__()
        data = self._request(seed=-1 if seed is None else seed)
        self.task_description = str(data["task"])
        self._done = False
        return self._observation(data), {}

    def step(self, action):
        if self._done:
            raise gym.error.ResetNeeded("Call reset first")
        action = np.asarray(action)
        if action.shape != (14,) or not np.isfinite(action).all():
            raise ValueError("Expected a finite 14-D action")
        data = self._request(action=action)
        term, trunc = bool(data["terminated"]), bool(data["truncated"])
        self._done = term or trunc
        info = {"is_success": bool(data["success"]), "clipped": int(data["clipped"])}
        return self._observation(data), float(info["is_success"]), term, trunc, info

    def render(self):
        return self._head.copy()

    def close(self):
        if self._request is not None:
            self._worker.__exit__(None, None, None)
            self._request = None
            self._done = True


gym.register("gym_milli/rj45", entry_point=RJ45, order_enforce=False)
