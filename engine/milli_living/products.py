"""Seeded product tasks with free objects and contact-based evaluators."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from .modelkit import rot
from .product_drawing import CONNECTORS, kit_for, placement, drawing
from .roster import HANDS


@dataclass(frozen=True)
class ProductSpec:
    key: str
    instruction: tuple[str, str]
    seconds: int = 60

    def __call__(self, seed):
        return Product(self, seed)


def _specs():
    for key, device, port in (
        ("mac-usb", "MacBook Pro", "USB-C"),
        ("mac-mag", "MacBook Pro", "MagSafe 3"),
        ("p52", "ThinkPad P52", "Slim Tip"),
        ("x230", "ThinkPad X230", "7.9 mm"),
    ):
        yield ProductSpec(
            key,
            (
                f"拿起电源线，将 {port} 插头接入 {device}，松开后保持就位。",
                f"Pick up the {port} plug, seat it in the {device} power port and release it. It must stay seated.",
            ),
        )
    yield ProductSpec(
        "jotter",
        (
            "把新笔芯插入已旋开的 Parker Jotter 前笔杆，松手后保持就位。",
            "Seat the new refill in the open Parker Jotter barrel and release the refill.",
        ),
    )
    yield ProductSpec(
        "jotter-change",
        (
            "从已旋开的 Parker Jotter 前笔杆中取出旧芯，放到一边，插入新芯后松手。",
            "Withdraw and set aside the old refill from the open Parker Jotter barrel. Seat and release the new refill.",
        ),
    )
    yield ProductSpec(
        "pods",
        (
            "把耳套扣到 AirPods Pro 2 耳机上，提起耳机并松开耳套，确认耳套仍固定。",
            "Attach the ear tip to the AirPods Pro 2 earbud. Lift the bud while leaving the tip unsupported.",
        ),
    )
    for key, zh, en in (("cabinet", "柜门", "cabinet door"), ("chest", "盒盖", "chest lid")):
        for suffix, cn, extra in (("", "", ""), ("-stocked", "装有物品的", "stocked ")):
            yield ProductSpec(
                key + suffix,
                (
                    f"拿起钥匙，插到位后转动开锁，将{cn}{zh}打开至少 40 度。",
                    f"Pick up the key, insert it fully, turn to unlock and open the {extra}{en} at least 40 degrees.",
                ),
            )


PRODUCTS = {"life/" + spec.key: spec for spec in _specs()}


def basis(k):
    return k.removesuffix("-stocked").removesuffix("-change")


# En bloc placement of the original sampled tabletop on the forward part
# of the bench. All six rigs receive the same (unmodified) object offsets.
SHIFTS = {
    "mac-usb": (456, 14, 0),
    "mac-mag": (456, 6, 0),
    "p52": (451, 60, 0),
    "x230": (451, 68, 0),
    "cabinet": (447, -31, 0),
    "chest": (449, 53, 0),
    "pods": (380, 36, 0),
    "jotter": (377, 5, -63),
}


def pose(d, name):
    x = d.body(name)
    return x.xpos.copy() * 1000, x.xmat.copy().reshape(3, 3)


def sep(d, obj, frame):
    p, R = pose(d, frame)
    q, S = pose(d, obj)
    return R.T @ (q - p), R.T @ S


def deg(R):
    return np.linalg.norm(Rotation.from_matrix(R).as_rotvec()) * 180 / np.pi


class Product:
    # Score at the end of a control interval using the same forward state
    # as the observation. Retention is measured in SI seconds.
    control_sampled = True

    def __init__(self, spec, seed):
        self.instruction = spec.instruction
        self.seed = seed
        self.key = k = spec.key
        self.category = name = basis(k)
        self.part = (
            "plug"
            if name in CONNECTORS
            else {"chest": "key", "cabinet": "key", "pods": "tip", "jotter": "cartridge"}[name]
        )
        self.mate = {"plug": "computer", "key": "lock", "cartridge": "barrel", "tip": "bud"}[
            self.part
        ]
        self.settle_seconds = 2.4 if name in ("jotter", "pods") else 0.3
        kit = kit_for(name, exchange=k != "jotter")
        if name in ("x230", "p52", "mac-mag"):
            # Tilt screen towards deck about its own physical hinge. This is a
            # starting layout parameter shared by all six arms. The full screen,
            # bezel and matching contact box undergo the exact same rigid transform.
            lid = next(x for x in kit.solids if x.zone == "display" and x.label == "lid")
            pivot = lid.p - lid.R[:, 1] * (lid.size[1] * 0.5 - 3.6)
            local = rot("x", 34 if name != "mac-mag" else 84)
            T = lid.R @ local @ lid.R.T
            for s in kit.surfaces:
                if s.zone == "display" and not s.label.startswith("hinge"):
                    s.vertices = pivot + (s.vertices - pivot) @ T.T
            lid.p = pivot + T @ (lid.p - pivot)
            lid.R = T @ lid.R
            kit.dims["arm_screen_open_deg"] = 72 if name != "mac-mag" else 19
        bodies = placement(kit, name, seed, SHIFTS[name][0], contents=k.endswith("-stocked"))
        if k == "jotter":
            del bodies["spent"]
        dx, dy, theta = SHIFTS[name]
        R = rot("z", theta)
        for v in bodies.values():
            if "parent" not in v:
                v["p"] = R @ v["p"] + [dx, dy, 0]
                v["R"] = R @ v["R"]

        self.kit = kit
        self.dim = kit.dims
        self.bodies = bodies
        self.layout = dict(
            transform_mm_deg=SHIFTS[name],
            screen_open_deg=self.dim.get("arm_screen_open_deg"),
            placement_mm={n: [b["p"], b["R"]] for n, b in bodies.items() if "parent" not in b},
            settle_s=self.settle_seconds,
        )

    def assemble(self, root):
        source = drawing(self.kit, self.bodies)
        root.find("option").attrib.update(source.find("option").attrib)
        root.find("compiler").attrib.update(usethread="false", fusestatic="false")
        defaults = source.find("default/geom").attrib
        root.find("asset").extend(source.find("asset"))
        world = root.find("worldbody")
        for obj in source.find("worldbody"):
            for geom in obj.iter("geom"):
                for key, value in defaults.items():
                    geom.attrib.setdefault(key, value)
                mask = int(geom.get("conaffinity", "1"))
                geom.set("conaffinity", str(mask | HANDS))
            world.append(obj)
        for constraint in source.iterfind("equality/*"):
            root.find("equality").append(constraint)

    def bind(self, m, d, arms):
        self.padset = np.array([pad for arm in arms for pad in arm.pads])
        for c in d.contact:
            if c.dist < -0.0001:
                names = [m.geom(g).name for g in c.geom]
                raise ValueError(
                    f"Initial overlap at seed {self.seed}: {names}, {c.dist*1000:.4f} mm"
                )
        self.starts = None
        self.hold = 0.0
        self.counters = dict(
            gripped=False, lifted=False, old_removed=False, mated=False, turned=False
        )
        self.spent_pinched = self.spent_free = False

    def measure(self, m, d, dt):
        if self.starts is None:
            self.starts = {n: pose(d, n)[0] for n in self.object_roots}
        k, o, a = self.key, self.part, self.mate
        u, R = sep(d, o, a)
        dz = pose(d, o)[0][2] - self.starts[o][2]
        off = np.linalg.norm(u[1:])
        ang = deg(R)
        axis = np.degrees(np.arccos(np.clip(R[0, 0], -1, 1)))
        contact = m.geom_bodyid[d.contact.geom]

        def fingers(n):
            bid = m.body(n).id
            tags = contact[np.any(contact == bid, axis=1)].reshape(-1)
            return np.isin(self.padset, tags).reshape(-1, 2)

        pads = fingers(o)
        h = self.counters
        h["gripped"] |= bool(np.any(pads.all(1)))
        h["lifted"] |= bool(np.any(pads.all(1)) and dz >= 6.0)
        released = not np.any(pads)
        gate = False
        metrics = dict(
            target=o,
            mate=a,
            xyz_in_mate_mm=u,
            axis_deg=axis,
            error_deg=ang,
            lateral_mm=off,
            lift_mm=dz,
            touch=pads.sum(1),
            released=released,
        )
        if o == "key":
            r = np.rad2deg(d.joint("joint/rotor").qpos[0])
            cab = self.category == "cabinet"
            opened = np.rad2deg(d.joint("joint/" + ("lock" if cab else "lid")).qpos[0])
            depth = self.dim["shoulder"]
            ok = h["lifted"] and depth - 0.9 < u[0] < depth + 0.35 and off < 0.50 and axis < 3.0
            h["mated"] |= bool(ok)
            h["turned"] |= bool(h["mated"] and r >= 80.0 and ok)
            metrics.update(rotor_deg=r, open_deg=opened, depth_mm=u[0], goal_mm=depth)
            if cab:
                metrics["bolt_mm"] = -1000.0 * d.joint("joint/bolt").qpos[0]
            gate = h["turned"] and opened >= 40.0
        elif o == "plug":
            depth = self.dim["usable_depth"]
            angle = axis if self.category == "x230" else min(ang, deg(R @ rot("x", 180)))
            ok = (
                h["lifted"]
                and depth - (0.23 if self.category == "mac-mag" else 0.5) <= u[0] <= depth + 0.36
                and off < (0.18 if self.category[:3] == "mac" else 0.3)
                and angle < 3.0
            )
            h["mated"] |= bool(ok)
            metrics.update(depth_mm=u[0], goal_mm=depth)
            gate = ok and released
        elif o == "cartridge":
            ok = h["gripped"] and -0.7 < u[0] < 1.15 and off < 0.56 and axis < 1.5
            if k == "jotter-change":
                q = sep(d, "spent", a)[0]
                dist = np.linalg.norm(q)
                touch_old = fingers("spent")
                if np.any(touch_old.all(1)):
                    if dist < 10:
                        self.spent_pinched = True
                    if self.spent_pinched and q[0] > 77.3:
                        self.spent_free = True
                old = self.spent_free and dist >= 85.0 and not touch_old.any()
                metrics.update(old_pinched=self.spent_pinched, old_pulled=self.spent_free)
                h["old_removed"] |= bool(old)
                metrics.update(old_xyz_mm=q, old_distance_mm=dist)
                ok = ok and old
            h["mated"] |= bool(ok)
            metrics.update(
                depth_mm=76.6 - u[0],
                goal_mm=76.6,
                barrel_lift_mm=pose(d, a)[0][2] - self.starts[a][2],
                holding_barrel=fingers(a).sum(1),
            )
            gate = ok and released
        else:
            # With the mouth of the tip facing up, the bud is the held part. A
            # loose skirt lying on the desk can never earn retention credit.
            bud_grip = bool(np.any(fingers("bud").all(1)))
            h["gripped"] |= bud_grip
            h["lifted"] |= bool(bud_grip and pose(d, "bud")[0][2] - self.starts["bud"][2] > 6.0)
            clips = [d.joint("joint/" + n).qpos[0] * 1000 for n in ("tab_A", "tab_B")]
            ok = (
                h["gripped"]
                and abs(u[0]) < 0.32
                and off < 0.30
                and min(ang, deg(R @ rot("x", 180))) < 6.0
                and max(map(abs, clips)) < 0.10
            )
            h["mated"] |= bool(ok)
            metrics.update(
                clip_mm=clips,
                depth_mm=2.77 - u[0],
                goal_mm=2.77,
                bud_lift_mm=pose(d, a)[0][2] - self.starts[a][2],
                holding_bud=fingers(a).sum(1),
            )
            gate = ok and h["lifted"] and released and bud_grip and dz > 6.0

        self.hold = self.hold + dt if gate else 0.0
        success = gate and (o == "key" or self.hold >= 0.24 - 1e-10)
        return dict(**metrics, **h, hold_s=self.hold, success=bool(success))
