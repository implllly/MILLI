import numpy as np
from ...rig import Chain, add, quat


def build(spec):
    files, chains, mounts = {}, [], {}
    from . import marvin
    root, files = marvin.build()
    mounts["head"] = ("Head depth_Link", "Marvin Pro depth housing / assumed FoV")
    for side in ("left", "right"):
        k = side[0].upper()
        wrist = f"Arm_{k}9_Link"
        b = root.find(f".//body[@name='{wrist}']")
        fixed = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0.]])
        add(b, "site", name=side+"_tcp", pos=(0, -.1965, 0), size=".0002",
            quat=quat(fixed.T), rgba="0 0 0 0")
        pads = tuple(f"Arm_{k}{i}_Link" for i in (10, 11))
        names = tuple(f"Joint{i}_{k}" for i in range(1, 8))
        names += tuple(f"Arm_{k}{i}_Joint" for i in (10, 11))
        chains.append(Chain(side, wrist, pads, names, 1, .0814,
                            (0., -.2, .6, -1.85, -.1, 0., 0.), True))
        mounts[side+"_wrist"] = ("Link_"+side.title()+"_wrist",
                                  "Marvin Pro wrist housing / MILLI +18 deg wedge, 77 deg vertical lens")
    return root, files, chains, mounts
