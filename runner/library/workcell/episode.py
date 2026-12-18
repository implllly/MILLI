"""Bind a registered start before handing the interface to a policy."""
from numbers import Integral

import gymnasium as gym

from robot_views import check_route


class FixedEpisode(gym.Wrapper):
    def __init__(self, native, trial, hand, views="mounted"):
        from milli_layouts.cameras import configure
        super().__init__(native)
        self.trial = trial
        self.hand = hand
        self.views = views
        self.control_hand = check_route(native, hand)
        configure(trial, native, views)

    def forward(self, q, side=None):
        from engine.milli_robots.motion import forward
        from precisionbench.servo import active_arms
        return forward(active_arms(self.env), q, side)

    def __getattr__(self, name):
        # Preserve the native inspection/debug API of Trial.open().
        return getattr(object.__getattribute__(self, "env"), name)

    def specification(self):
        spec = self.env.specification()
        spec["routing"] = {"hand": self.hand, "control_hand": self.control_hand, "views": self.views}
        return spec

    def interface(self):
        from precisionbench.evaluation import describe
        return describe(self.env, self.trial)

    def reset(self, *, seed=None, options=None):
        if seed is not None and (isinstance(seed, bool) or not isinstance(seed, Integral)
                                 or seed != self.trial.seed):
            raise ValueError("fixed case requires its registered seed. Use a task number to resample.")
        return self.env.reset(seed=self.trial.seed, options=options)
