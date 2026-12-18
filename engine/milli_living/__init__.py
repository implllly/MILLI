"""Everyday workcells and optional household tasks, separate from the frozen 33."""

from dataclasses import dataclass
from .photo import Photo
from .buds import Buds
from .desk import Desk
from .stapler import Stapler
from .zipper import Wardrobe
from .laundry import Laundry
from .roster import PLATFORMS
from engine.milli_robots import resolve as robot_spec
from engine.milli_robots.protocol import protocol
from .domestic import SCENES, resolve
from .products import PRODUCTS

EXPANSION = tuple(PRODUCTS) + tuple(SCENES)

VERSION = "everyday-1"
DUAL_ARMS = tuple(k for k in PLATFORMS if robot_spec(k).dual)
TASKS = {
    "life/lens": (Photo, "lens_path", ("misindex", "unlocked")),
    "life/earbuds": (Buds, "bud_path", ("swapped", "open")),
    "life/binder": (Desk, "binder_path", ("skew", "open")),
    "life/stapler": (Stapler, "stapler_path", ("edge", "open")),
    "life/zipper": (Wardrobe, "zipper_path", ("unseated",)),
    "life/lint-filter": (Laundry, "filter_path", ("miss",)),
}


@dataclass(frozen=True)
class Case:
    task: str
    arm: str
    start: str = "feed"

    @property
    def scene(self):
        if self.task in PRODUCTS:
            return PRODUCTS[self.task]
        if self.task in SCENES:
            return resolve(self.task)
        return TASKS[self.task][0]

    @property
    def cameras(self):
        return robot_spec(self.arm, "everyday", self.task).cameras

    @property
    def faults(self):
        if self.task in EXPANSION:
            return ()
        return TASKS[self.task][2]

    def open(self, observation="rgb_proprio", command="joint", *, hz=20, horizon=None,
             width=320, samples=4, stride=1, maximum_chunk=12, language="zh",
             render_threads=1, posture=None, views="mounted", hand="auto", contact_profile=None):
        from .env import Everyday
        if posture not in (None, "home") or hand != "auto":
            raise ValueError("Everyday starts at home with all installed arms active")
        # All arms move here, so the active and mounted camera sets coincide.
        p = protocol(self.start, self.cameras, self.scene.seconds, views=views, hand=hand,
                     observation=observation, command=command, hz=hz, horizon=horizon,
                     width=width, samples=samples, stride=stride, maximum_chunk=maximum_chunk,
                     language=language, render_threads=render_threads)
        if contact_profile is not None and self.task != "life/earbuds":
            raise ValueError("contact_profile applies only to life/earbuds")
        return Everyday(self, p, contact_profile=contact_profile)


def task(key, arm="ac"):
    if key not in TASKS and key not in EXPANSION:
        raise KeyError(f"expected a workcell in {tuple(TASKS)+EXPANSION}")
    robot_spec(arm, "everyday", key)
    return Case(key, arm)
