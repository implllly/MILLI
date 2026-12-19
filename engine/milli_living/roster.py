"""Compatibility imports and Everyday scene assembly."""
from engine.milli_robots import available
from engine.milli_robots.rig import (
    AC_PATH, DT, DETAIL, FIXED, GUIDE, HANDS, LEFT, PART, RIGHT,
    Chain, add, attach, base, configure, fmt, quat, yaw, compile_model,
)

from .mounts import station_contacts
from .self_collision import enable_self_collision

PLATFORMS = available("everyday")

__all__ = [
    "AC_PATH", "DT", "DETAIL", "FIXED", "GUIDE", "HANDS", "LEFT", "PART", "RIGHT",
    "Chain", "add", "attach", "base", "configure", "fmt", "quat", "yaw", "compile_model",
    "PLATFORMS", "compile_rig",
]


def compile_rig(platform, scene=None):
    def populate(root):
        enable_self_collision(root, platform)
        if scene is None:
            station_contacts(root, platform)
            return
        from .domestic import SCENES, assemble
        from .products import Product
        # A renderer category need not match the Python module name.
        kind = (type(scene).__module__.rsplit(".", 1)[-1], type(scene).__name__)
        if isinstance(scene, Product) or kind in SCENES.values():
            assemble(scene, root)
        else:
            scene.assemble(root)
        station_contacts(root, platform)
    return compile_model(platform, populate)
