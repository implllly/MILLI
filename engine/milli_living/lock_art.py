"""Indexed, full-resolution DrLex/athey/devonjones geometry. See lock_assets."""

from pathlib import Path

import numpy as np
from artkit import frame, mat, mesh, paint


def build():
    paint(
        "box enamel",
        "b66d42",
        0.462,
        grain=0.026,
        scale=724.0,
        coat=0.148,
        texture="plywood",
        stretch=(0.62, 1.42, 1.93),
    )
    paint("box straps", "59442e", 0.438, 0.71, grain=0.061, scale=0.38, coat=0.083)
    paint("bow brass", "bd8a47", 0.315, 0.75, grain=0.028, scale=0.116, coat=0.12)
    paint("box spring", "332c28", 0.36, 0.36, grain=0.032, scale=0.18)
    with np.load(
        Path(__file__).with_name("lock_assets") / "details.npz", allow_pickle=False
    ) as parts:
        for stem, parent, finish in [
            ("Chest", "box", "box enamel"),
            ("Lid", "box/lid", "box enamel"),
            ("Latch_upper", "box/lid", "box spring"),
            ("Latch_lower", "box/leaf", "box spring"),
            ("Key-round", "bow", "bow brass"),
        ]:
            v, f = parts[stem + "_v"], parts[stem + "_f"]
            model = mesh(frame(parent), finish, v, f, smooth=31.0)
            if stem in ("Lid", "Chest"):
                # Paint follows raised bands, front escutcheon and hinge.
                x, y, z = v[f].mean(1).T
                band = (abs(abs(x) - 46.2) < 5.15) | (abs(x) > 72.4)
                lip = (abs(z - 60.0) < 2.35) | (z < 3.2)
                plate = (abs(x) < 13.1) & (y > 43.21) & (z > 23.0) & (z < 68.0)
                accent = band | lip | plate | (y < -44.4)
                model.data.materials.append(mat("box straps"))
                model.data.polygons.foreach_set("material_index", accent.astype(np.int32))
