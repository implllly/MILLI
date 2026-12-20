"""Native, calibrated scenes. Keep the lifetime of each rig inside its session."""
from contextlib import contextmanager

from milli_sim import environment


class TaskScene:
    """Expose the real task's controller, observations, renderer and scoring hooks."""

    def __init__(self, case, env):
        self.case = case
        self.env = env

    def _assembly(self):
        # Random industrial episodes replace their native assembly on reset.
        native = getattr(self.env, "native", self.env)
        if native is None:
            raise RuntimeError("reset the task before accessing the model")
        return getattr(native, "a", native)

    @property
    def model(self):
        return self._assembly().m

    @property
    def data(self):
        return self._assembly().d

    def reset(self, *, seed=None):
        return self.env.reset(seed=seed)

    def step(self, action):
        return self.env.step(action)

    def report(self):
        return self.env.report()

    def render(self):
        return self.env.render()

    def interface(self):
        return self.env.interface()


@contextmanager
def open_task(*, task_id=None, robot=None, case_key=None, observation="proprio", **settings):
    """Open a fresh task or an exact registered trial. Call reset before use."""
    if (task_id is None) == (case_key is None):
        raise ValueError("supply either task_id or case_key")
    with environment(case_key, task_id=task_id, robot=robot,
                     observation=observation, **settings) as (case, env):
        yield TaskScene(case, env)
