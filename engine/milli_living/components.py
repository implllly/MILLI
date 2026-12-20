"""Install catalog components in native task order without changing observer names."""
import json
from functools import lru_cache

import numpy as np

from engine.catalog import ROOT, catalog
from .roster import add, fmt, quat, yaw


@lru_cache(maxsize=1)
def _assets():
    return catalog()


def assemble_parts(root, layout, poses):
    """Use fixed scenery from the layout and freshly sampled poses for movable parts."""
    path = ROOT.parent / "scenes" / "everyday" / (layout + ".json")
    world = root.find("worldbody")
    for item in json.loads(path.read_bytes())["instances"]:
        key = item["asset"]
        source = _assets()[key].task_tree()
        body = source.find("worldbody/body")
        name = body.get("name")
        if name in poses:
            xyz, angle = poses[name]
            body.set("pos", fmt(np.asarray(xyz) * .001))
            body.set("quat", quat(yaw(angle) if np.isscalar(angle) else angle))
            world.append(body)
        else:
            # Keep the support and background geoms directly in worldbody.
            geom, = body
            if geom.tag != "geom":
                raise ValueError(f"Missing placement for {name}")
            geom.set("pos", fmt(item["position"]))
            world.append(geom)
        for tag in ("asset", "tendon", "equality", "contact"):
            for section in source.findall(tag):
                parent = root.find(tag)
                if parent is None:
                    parent = add(root, tag)
                parent.extend(section)
