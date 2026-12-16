"""Bind a registered start before handing the interface to a policy."""
from numbers import Integral

import gymnasium as gym

from robot_views import AC_VIEWS, check_route


class FixedEpisode(gym.Wrapper):
    def __init__(self, native, trial, hand, legacy):
        super().__init__(native)
        self.trial = trial
        self.hand = hand
        self.legacy = legacy
        self.control_hand = check_route(native, hand)
        if trial.arm == "ac" and native.protocol.has_rgb:
            if legacy and trial.track != 'base':
                from milli_layouts.cameras import configure
                configure(trial, native, "active")
            elif not legacy and native.protocol.cameras != AC_VIEWS:
                raise ValueError("incomplete AC-One camera rig")

    def __getattr__(self, name):
        # Preserve the native inspection/debug API of Trial.open().
        return getattr(object.__getattribute__(self, "env"), name)

    def specification(self):
        spec = self.env.specification()
        if not self.legacy:
            spec["routing"] = {"hand": self.hand, "control_hand": self.control_hand}
        return spec

    def interface(self):
        from precisionbench.evaluation import describe
        return describe(self.env, self.trial)

    def reset(self, *, seed=None, options=None):
        if seed is not None and (isinstance(seed, bool) or not isinstance(seed, Integral)
                                 or seed != self.trial.seed):
            raise ValueError("fixed case requires its registered seed. Use a task number to resample.")
        return self.env.reset(seed=self.trial.seed, options=options)
