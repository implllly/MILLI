"""Optional, free household contents for a second furniture layout.

Dimensions and mass are visual estimates. These are passive scene contents,
not additional fixtures or calibrated interaction targets. They have no
attachments to the case. Nothing is added to the key or the latch.
"""

import mujoco as mj
import numpy as np

from .modelkit import UP, I, rot, slab, turn


class ContentsGuard:
    """Latch complete exits and desk contact, even if an item subsequently returns."""

    def __init__(self, m, cabinet, interior_mm):
        self.frame = m.body("cabinet" if cabinet else "lock").id
        self.desk = m.geom("desk").id
        items = ("journal", "jade", "cream") if cabinet else ("bangle", "band")
        self.bodies = np.array([m.body(name).id for name in items])
        self.retained = np.ones(len(items), bool)
        self.off_desk = np.ones(len(items), bool)
        lo, hi = np.asarray(interior_mm) * 0.001
        self.center = (lo + hi) / 2
        self.half = (hi - lo) / 2

        # Query the moving interior against the actual collision pieces without
        # adding a fictitious body, contact or constraint to the simulated scene.
        spec = mj.MjSpec()
        spec.worldbody.add_geom(type=mj.mjtGeom.mjGEOM_BOX, size=self.half)
        self.pieces = []
        for body in self.bodies:
            ids = np.flatnonzero((m.geom_bodyid == body) & (m.geom_contype != 0))
            if not len(ids):
                raise ValueError("missing collision geometry for stocked item")
            for g in ids:
                spec.worldbody.add_geom(type=m.geom_type[g], size=m.geom_size[g])
            self.pieces.append(ids)
        self.model = spec.compile()
        self.data = mj.MjData(self.model)
        self.data.geom_xmat[0] = np.eye(3).ravel()

    def observe(self, m, d):
        pairs = d.contact.geom
        if self.desk in pairs:
            hits = m.geom_bodyid[pairs[np.any(pairs == self.desk, axis=1)]]
            self.off_desk &= ~np.isin(self.bodies, hits)

        R = d.xmat[self.frame].reshape(3, 3)
        start = 1
        for i, ids in enumerate(self.pieces):
            if self.retained[i]:
                centers = (d.geom_xpos[ids] - d.xpos[self.frame]) @ R - self.center
                # A center inside proves partial overlap. Otherwise check the
                # full solids, including rotated edges and hollow ring segments.
                if not np.any(np.all(abs(centers) <= self.half, axis=1)):
                    indexes = slice(start, start + len(ids))
                    self.data.geom_xpos[indexes] = centers
                    self.data.geom_xmat[indexes] = (
                        R.T @ d.geom_xmat[ids].reshape(-1, 3, 3)
                    ).reshape(-1, 9)
                    self.retained[i] = any(
                        mj.mj_geomDistance(self.model, self.data, 0, j, 0.001, None) <= 0
                        for j in range(start, start + len(ids))
                    )
            start += len(ids)


def _journal(k, body, cloth, size):
    depth, width, h = size

    def detail(name, pos, dims, material, rad=0.84, bevel=0.38):
        k.part(body, name, material, slab(dims, rad, bevel, 6), pos, zone="contents")

    for side in (-1, 1):
        detail(
            "book cloth " + str(side),
            (0, 0, (h / 2 - 0.825) * side),
            (depth, width, 1.65),
            cloth,
            3.68,
            0.58,
        )
    detail(
        "paper block",
        (0.2, 0.0, 0.0),
        (depth - 4.6, width - 5.6, h - 3.30),
        "page_stock",
        1.26,
        0.54,
    )
    detail(
        "rounded spine",
        (-depth / 2 + 1.53, 0.0, 0.0),
        (3.06, width - 0.2, h - 0.16),
        cloth,
        1.47,
        1.29,
    )
    for s in (-1, 1):
        for j in (12.0, 14.5):
            detail(
                f"spine rule {s}/{j}",
                (-depth / 2 - 0.017, s * (width / 2 - j), 0),
                (0.039, 0.86, h - 3.2),
                "foil",
                0.018,
                0.008,
            )
        for j in range(1, 7):
            detail(
                f"page signature {s}/{j}",
                (1.0, s * (width / 2 - 2.8), (h - 3.3) * (j / 7 - 0.5)),
                (depth - 6.8, 0.077, 0.129),
                "paper_fibre",
                0.038,
                0.025,
            )
    detail(
        "marker", (depth / 2 - 2.0, width * 0.256, h * 0.041), (18.0, 7.4, 0.34), "silk", 0.54, 0.13
    )
    k.box(body, "clothbound journal", [0, 0, 0], size, I, "contents", 0.66)


def _porcelain(k, body, col, scale):
    # A small lidded ceramic jar. Its lid is part of this single passive prop.
    shape = [
        (0.0, 24.0),
        (0.04, 25.93),
        (0.61, 26.64),
        (2.69, 26.83),
        (3.12, 28.49),
        (4.41, 32.49),
        (7.7, 35.46),
        (13.0, 37.49),
        (19.0, 38.45),
        (28.0, 38.82),
        (36.82, 37.85),
        (44.0, 35.49),
        (47.26, 33.28),
        (50.64, 29.88),
        (51.18, 29.81),
        (52.46, 30.55),
        (53.0, 30.54),
        (53.52, 29.77),
    ]
    lid = [
        (53.85, 29.89),
        (54.13, 30.42),
        (55.21, 30.81),
        (56.47, 30.5),
        (58.12, 28.73),
        (60.74, 23.64),
        (62.35, 15.62),
        (63.01, 8.88),
        (63.42, 6.14),
        (64.31, 4.87),
        (65.19, 4.86),
        (67.03, 6.69),
        (68.82, 7.46),
        (69.97, 7.33),
        (70.97, 6.65),
        (71.73, 4.76),
        (72.0, 1.14),
    ]
    for name, curve, mat in [
        ("pot", shape, col),
        ("cover", lid, col),
        ("mouth ring", [(53.49, 28.1), (53.89, 28.1)], "silk"),
        ("thin gilding", [(55.51, 30.78), (55.94, 30.72), (55.94, 30.43), (55.51, 30.44)], "foil"),
    ]:
        k.part(
            body,
            name,
            mat,
            turn(np.asarray(curve) * scale, 88, name == "thin gilding"),
            R=UP,
            zone="contents",
        )
    for i, (z, r, h) in enumerate(
        [
            (1.65, 26.0, 3.3),
            (9.0, 34.0, 11.4),
            (29.15, 38.31, 28.9),
            (51.13, 30.24, 15.06),
            (61.2, 14.0, 5.08),
            (67.8, 6.7, 8.4),
        ]
    ):
        k.cylinder(
            body,
            "ceramic band " + str(i),
            [0, 0, z * scale],
            r * scale,
            h * scale,
            UP,
            "contents",
            0.43,
        )


def _band(k, body, rad, h, thick, col):
    # A ring with a real open centre. Convex segments leave that centre
    # accessible to contact queries and rest on a continuous narrow edge.
    z = h / 2
    i = rad - thick
    edge = min(0.68, thick * 0.42)
    curve = [
        (-z, i + edge * 0.81),
        (-z, rad - edge),
        (-z + 0.19, rad - edge * 0.21),
        (-z + edge, rad - 0.06),
        (0.0, rad),
        (z - edge, rad - 0.06),
        (z - 0.19, rad - edge * 0.21),
        (z, rad - edge),
        (z, i + edge * 0.81),
        (z - 0.18, i + 0.063),
        (z - edge, i),
        (-z + edge, i),
        (-z + 0.16, i + 0.087),
    ]
    k.part(body, "formed band", col, turn(curve, 136, True), R=UP, zone="contents")
    if rad > 20:
        for s in [-1, 1]:
            profile = [
                (s * 0.73, rad - 0.09),
                (s * 0.73, rad + 0.021),
                (s * 0.94, rad + 0.016),
                (s * 0.94, rad - 0.09),
            ]
            k.part(
                body, f"gold edge {s}", "foil", turn(profile[::s], 128, True), R=UP, zone="contents"
            )
    count = 24 if rad > 20 else 16
    for j in range(count):
        a = (j + 0.5) * 360 / count
        R = rot("z", a)
        m = rad - thick * 0.5
        k.box(
            body,
            "band " + str(j),
            R @ [m, 0.0, 0.0],
            [thick * 0.98, 2 * m * np.tan(np.pi / count), h],
            R,
            "contents",
            0.46,
        )


def stock(k, free, origin, rng):
    loc = np.asarray(origin)
    u = rng.uniform
    if k.product == "cabinet":
        from .household_case import SEAT

        shelf = SEAT + 2.53 + 12.9
        # Book axes are local. Reserve a real gap for the lock case inside
        # the closed door and the entire width of the shelf edge.
        _journal(k, "journal", "bookcloth", (155.0, 216.0, 21.4))
        free(
            "journal",
            loc + [u(129, 146), u(-138, -112), -135.6 + 10.7 + 0.128],
            rot("z", u(-6.2, 4.3)),
            0.416,
        )
        for body, col, s, x, y, a in [
            ("jade", "celadon", 1.0, 112, -178, 0.214),
            ("cream", "rice_glaze", 0.814, 144, -66, 0.127),
        ]:
            _porcelain(k, body, col, s)
            free(
                body,
                loc + [x + u(-12, 15), y + u(-12, 12), shelf + u(0.071, 0.29)],
                rot("z", u(-133, 135)),
                a,
            )
    else:
        floor = -k.dims["lock_height"] + 3.75 + 4.56 + 3.78
        _band(k, "bangle", 33.21, 5.44, 2.18, "silver_band")
        _band(k, "band", 10.57, 3.84, 2.11, "foil")
        free(
            "bangle",
            loc + [u(91, 108), u(-71, -58), floor + 2.72 + 0.063],
            rot("z", u(0, 90)),
            0.0273,
        )
        free(
            "band", loc + [u(119, 137), u(-7, 9), floor + 1.92 + 0.081], rot("z", u(0, 90)), 0.00526
        )
    k.dims["contents"] = "loose"
