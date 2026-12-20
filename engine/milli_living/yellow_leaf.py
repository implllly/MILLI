"""Balcony plant. Golden pothos dimensions with modeled surface curvature.

The target's senescence, material response and injury thresholds are simulated.
See leaf_assets/SOURCE.md for measurements, derived geometry and limitations.
"""

import math

import mujoco as mj
import numpy as np
from shapely import MultiPoint

from .canopy import AREA, INTERNODE, LENGTH, ORGANS, WIDTH, blade_surface, surfaces, vines
from .mounts import RISERS, RISER_HEIGHT
from .parts import add, body, box, inertia
from .plant_pot import SOIL_Z, pot
from .roster import FIXED, HANDS, PART, yaw

SOURCE = "10.21273/HORTSCI18177-24"
BREAK_N = np.array([0.30] + [0.95] * (len(ORGANS) - 1))
FRACTURE_S = 0.006
TISSUE = dict(category=PART, mask=PART | FIXED | HANDS, mu=0.57, ref=0.002)
GREEN = ((0.047, 0.178, 0.008), (0.12, 0.307, 0.026), (0.043, 0.213, 0.021), (0.112, 0.241, 0.013))
YELLOW = (0.79, 0.447, 0.023)

# Candidate old leaves on four different cuttings. The view-angle bounds
# come from ray tests through the rest of the plant (see check_yellow_leaf).
# Keep the same plant dimensions and collision surfaces for every view.
PATTERNS = ((0, -28, 21), (15, -43, -23), (17, -42, -26), (21, 16, 37))


def _shell(grid):
    """Bound the actual rendered surface on both sides of each local normal."""
    sheet = blade_surface(grid)
    tangent, transverse = np.gradient(sheet, axis=(0, 1))
    normal = np.cross(tangent, transverse)
    normal *= 0.34 / np.maximum(np.linalg.norm(normal, axis=2, keepdims=True), 1e-12)
    return np.stack([sheet - normal, sheet + normal], axis=2)


def _clear_risers(leaves, xy, azimuth):
    # Only the trailing blade tips descend to the base plates. Use the
    # same rows and thickness as the convex contact patches below.
    rotation = yaw(azimuth)[:2, :2]
    for start, petiole, grid in leaves:
        origin = start + petiole
        if SOIL_Z + origin[2] + grid[:, :, 2].min() - 0.34 > RISER_HEIGHT:
            continue
        shell = _shell(grid)
        for row in range(0, 48, 12):
            strip = shell[row : row + 13].reshape(-1, 3) + origin
            if SOIL_Z + strip[:, 2].min() <= RISER_HEIGHT:
                if RISERS.intersects(MultiPoint(xy + strip[:, :2] @ rotation.T).convex_hull):
                    return False
    return True


def _bend(node, key, axis, k, d, m):
    add(
        node,
        "joint",
        name=key,
        type="hinge",
        axis=axis,
        stiffness=k,
        damping=d,
        armature=m,
        limited="false",
    )


class YellowLeaf:
    category = "yellow_leaf"
    seconds = 32.0
    instruction = (
        "在阳台绿萝中找到半遮挡的黄叶，摘下并拿走，别伤到绿叶或碰倒花盆。",
        "Remove the partly hidden yellow leaf without tearing green leaves or tipping the pot.",
    )

    def __init__(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(seed)
        self.pattern, lo, hi = PATTERNS[int(rng.integers(len(PATTERNS)))]
        # The third trailing stem sits high and behind the pot. Keep both
        # node and blade inside even the steepest head camera's field of
        # view, preserving the span of lateral and depth variation.
        low, high = {17: (442.0, 481.0), 21: (382.0, 439.0)}.get(self.pattern, (424.0, 481.0))
        radius = 54.0 if self.pattern in (15, 17) else 79.0
        for _ in range(128):
            self.xy = rng.uniform((low, -radius), (high, radius))
            offset = math.radians(rng.uniform(lo, hi))
            self.side = 1 if rng.random() < 0.5 else -1
            leaves = surfaces(self.side, self.pattern)
            start, petiole, _ = leaves[0]
            xy = start + petiole
            self.azimuth = float(
                math.atan2(12.0 - self.xy[1], 92.0 - self.xy[0])
                - math.atan2(xy[1], xy[0])
                + self.side * offset
            )
            if _clear_risers(leaves, self.xy, self.azimuth):
                break
        else:
            raise ValueError("Could not place the trailing leaves clear of the base plates")
        self.layout = dict(
            site="balcony-floor",
            pot_xy_mm=self.xy.tolist(),
            yaw=self.azimuth,
            species="Epipremnum aureum",
            leaf_count=len(ORGANS),
            source_doi=SOURCE,
            blade_max_mm=[LENGTH, WIDTH],
            area_reference_mm2=AREA,
            internode_mm=INTERNODE,
            revision="pothos-4",
            side=self.side,
            pattern=self.pattern,
            separation_N=BREAK_N.tolist(),
        )

    def assemble(self, root):
        w = root.find("worldbody")
        box(w, "balcony/floor", (0, 0, -30), (3900, 4100, 60), mu=0.82, ref=0.002)
        plant = pot(w, self.xy, self.azimuth)
        asset = root.find("asset")
        if asset is None:
            asset = add(root, "asset")
        eq = root.find("equality")
        if eq is None:
            eq = add(root, "equality")
        exclude = root.find("contact")
        if exclude is None:
            exclude = add(root, "contact")
        stem = body(plant, "sapling/stem", (0, 0, SOIL_Z))
        _bend(stem, "stem/roll", (1, 0, 0), 0.28, 0.004, 0.000006)
        _bend(stem, "stem/flex", (0, 1, 0), 0.28, 0.004, 0.000006)
        inertia(stem, 0.012, (0, 0, 44.0), (32.0, 54.0, 48.0))
        for i, vine in enumerate(vines(self.side)):
            for j, (p, q) in enumerate(zip(vine, vine[1:])):
                add(
                    stem,
                    "geom",
                    name=f"vine{i}/joint{j}",
                    type="capsule",
                    size=0.00245,
                    fromto=np.r_[p, q] * 0.001,
                    mass=0,
                    group=3,
                    contype=PART,
                    conaffinity=FIXED | PART | HANDS,
                    rgba=(0.085, 0.19, 0.015, 1),
                )
        for i, (start, vector, grid) in enumerate(surfaces(self.side, self.pattern)):
            label = f"leaf{i}"
            xyz = yaw(self.azimuth) @ start + np.r_[self.xy, SOIL_Z + 0.025]
            stalk = body(w, label + "/stem", xyz, self.azimuth, free=True)
            length = np.linalg.norm(vector)
            inertia(stalk, 0.00023, vector * 0.5, (length * 0.28,) * 3)
            add(
                stalk,
                "geom",
                name=label + "/petiole",
                type="capsule",
                size=0.00114,
                fromto=np.r_[np.zeros(3), vector] * 0.001,
                mass=0,
                group=3,
                contype=PART,
                conaffinity=FIXED | PART | HANDS,
                # Bending lives in the joints. The thin petiole surface
                # itself must resolve on the same timescale as the blade
                # instead of using MuJoCo's 20 ms bulk contact default.
                solref=(0.0015, 1.0),
                solimp=(0.95, 0.995, 0.0002),
                rgba=(0.12, 0.23, 0.032, 1),
            )
            add(exclude, "exclude", body1="sapling/stem", body2=label + "/stem")
            add(
                eq,
                "weld",
                name=label + "/node",
                body1="sapling/stem",
                body2=label + "/stem",
                solref=(0.0015, 1),
                solimp=(0.99, 0.999, 0.0001),
                torquescale=0.025,
            )
            blade = body(stalk, label + "/blade", vector)
            _bend(blade, label + "/bend", (0, 1, 0), 0.011, 0.00017, 0.0000007)
            _bend(blade, label + "/swing", (1, 0, 0), 0.011, 0.00017, 0.0000007)
            inertia(blade, 0.00063, grid.mean(axis=(0, 1)), (27.0, 31.0, 37.0))
            # Eight small convex collision patches per curved blade preserve
            # curvature and leave space behind a curled margin.
            shell = _shell(grid)
            for j in range(4):
                for k in range(2):
                    key = label + f"/patch{j}{k}"
                    v = shell[12 * j : 12 * j + 13, 12 * k : 12 * k + 13].reshape(-1, 3)
                    add(asset, "mesh", name=key, vertex=v.ravel() * 0.001)
                    rgb = GREEN[i % len(GREEN)] if i else YELLOW
                    add(
                        blade,
                        "geom",
                        name=key,
                        type="mesh",
                        mesh=key,
                        contype=PART,
                        conaffinity=PART | FIXED | HANDS,
                        group=3,
                        rgba=(*rgb, 1.0),
                        mass=0,
                        solref=(0.002, 1.0),
                        friction=(0.65, 0.0003, 0.00003),
                    )

    def bind(self, m, d, arms):
        n = len(ORGANS)
        self.links = np.array([m.equality(f"leaf{i}/node").id for i in range(n)])
        self.roots = np.array([m.body(f"leaf{i}/stem").id for i in range(n)])
        self.blades = np.array([m.body(f"leaf{i}/blade").id for i in range(n)])
        self.stem = m.body("sapling/stem").id
        self.soil = m.body("sapling/soil").id
        self.hands = [tuple(a.pads) for a in arms]
        self.peak = np.zeros(n)
        self.overload = np.zeros(n)
        self.torn = np.zeros(n, dtype=bool)
        self.gripped = self.captured = self.damaged = False
        self.controlled = False
        self.loaded_hands = self.pending_hands = set()
        self.held_s = 0.0
        self.attachment = surfaces(self.side, self.pattern)[0][0] * 0.001

    def measure(self, m, d, elapsed):
        target = {int(self.roots[0]), int(self.blades[0])}
        # Orient normals consistently out of the target. Two pads pushing the
        # same face of a leaf together are not an opposing precision grip.
        normals = {}
        for pair, frame in zip(m.geom_bodyid[d.contact.geom], d.contact.frame):
            a, b = pair
            if a in target:
                normals.setdefault(b, []).append(frame[:3])
            if b in target:
                normals.setdefault(a, []).append(-frame[:3])
        pinches = {
            (left, right)
            for left, right in self.hands
            if any(u @ v < -0.5 for u in normals.get(left, ()) for v in normals.get(right, ()))
        }
        pinched = bool(pinches)
        self.gripped |= pinched and not self.torn[0]
        # Each active weld contributes 3 force + 3 torque rows. Require a
        # sustained resultant load to avoid counting a single impact impulse.
        forces = np.zeros((len(ORGANS), 3))
        eq = d.efc_type == int(mj.mjtConstraint.mjCNSTR_EQUALITY)
        ids = d.efc_id[eq]
        loads = d.efc_force[eq]
        for i, link in enumerate(self.links):
            row = loads[ids == link]
            if row.size == 6:
                forces[i] = row[:3]
        load = np.linalg.norm(forces, axis=1)
        self.peak = np.maximum(self.peak, load)
        self.overload = np.where(load > BREAK_N, self.overload + elapsed, 0.0)
        rupture = (~self.torn) & (self.overload >= FRACTURE_S)
        # Bridge only the rupture sample. The same hand must pinch under
        # load immediately before and after, with one pad still touching
        # at rupture. A fallen leaf picked up later cannot establish this.
        if self.pending_hands:
            self.controlled |= elapsed <= 0.002 and bool(self.pending_hands & pinches)
            self.pending_hands = set()
        if rupture[0]:
            self.captured = pinched
            self.controlled = pinched
            if not pinched and elapsed <= 0.002:
                self.pending_hands = {
                    hand for hand in self.loaded_hands if any(p in normals for p in hand)
                }
        self.loaded_hands = pinches if self.overload[0] > 0.0 else set()
        if rupture.any():
            d.eq_active[self.links[rupture]] = 0
            self.torn |= rupture
        origin = d.xpos[self.stem] + d.xmat[self.stem].reshape(3, 3) @ self.attachment
        separation = float(np.linalg.norm(d.xpos[self.roots[0]] - origin))
        # Irreversible failure even if the plant is later righted.
        self.damaged |= bool(
            self.torn[1:].any() or d.xmat[self.soil, 8] < 0.90 or d.xmat[self.stem, 8] < 0.60
        )
        removed = self.controlled and pinched and separation > 0.035
        self.held_s = self.held_s + elapsed if removed else 0.0
        return dict(
            success=bool(self.held_s >= 0.15 and not self.damaged),
            gripped=bool(self.gripped),
            grasped_at_rupture=self.captured,
            controlled_detachment=self.controlled,
            detached=bool(self.torn[0]),
            green_lost=int(self.torn[1:].sum()),
            damaged=self.damaged,
            root_gap_mm=separation * 1000,
            held_s=self.held_s,
            peak_load_N=self.peak.tolist(),
            load_N=load.tolist(),
        )
