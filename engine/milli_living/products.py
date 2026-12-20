"""Seeded product tasks with free objects and contact-based evaluators."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from .finger_contact import finger_bodies
from .modelkit import rot
from .product_drawing import CONNECTORS, kit_for, placement, drawing, frame, scene_root
from engine.catalog import part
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


def _tip_fit(d, u, R):
    clips = [d.joint("joint/" + n).qpos[0] * 1000 for n in ("tab_A", "tab_B")]
    aligned = (
        abs(u[0]) < 0.32
        and np.linalg.norm(u[1:]) < 0.30
        and min(deg(R), deg(R @ rot("x", 180))) < 6.0
        and max(map(abs, clips)) < 0.10
    )
    return aligned, clips


class Product:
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
        # Sample opening and suspended fit on the 2 ms actuator grid. Other
        # products retain their original end-of-control-interval clock.
        self.control_sampled = self.part not in ("key", "tip")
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
        dx, dy, theta = SHIFTS[name]
        bodies = placement(kit, name, seed, dx, shift_y=dy, contents=k.endswith("-stocked"))
        if k == "jotter":
            del bodies["spent"]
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
        # Keep the task's original names and ordering for its observers.
        settings, _, _ = scene_root(self.category)
        root.find("option").attrib.update(settings.find("option").attrib)
        root.find("compiler").attrib.update(usethread="false", fusestatic="false")
        world = root.find("worldbody")
        desk = part("fixtures", "product_table").find("worldbody/body/geom")
        desk.set("pos", "0 0 -.017")
        world.append(desk)
        meshes = []
        for name, row in self.bodies.items():
            if "parent" in row:
                continue
            family = self.category
            if name in ("journal", "jade", "cream", "bangle", "band", "spent"):
                family = self.key
            source = part("everyday", family.replace("-", "_") + "_" + name)
            obj = source.find("worldbody/body")
            obj.attrib.update(frame(row["p"], row["R"]))
            if name == "plug":
                # Cable segment lengths, inertia and geometry depend on the sampled route.
                dynamic = drawing(self.kit, self.bodies)
                cable = dynamic.find(".//body[@name='cord00']")
                for geom in cable.iter("geom"):
                    for key, value in dynamic.find("default/geom").attrib.items():
                        geom.attrib.setdefault(key, value)
                    geom.set("conaffinity", str(int(geom.get("conaffinity", "1")) | HANDS))
                obj.remove(obj.find("body[@name='cord00']"))
                obj.insert(2, cable)
            world.append(obj)
            meshes.extend(source.findall("asset/*"))
            root.find("equality").extend(source.findall("equality/*"))
        # Product drawing numbers convex meshes in original solid order.
        root.find("asset").extend(sorted(meshes, key=lambda m: int(m.get("name")[6:])))

    def bind(self, m, d, arms):
        if self.category == "mac-mag":
            from .magsafe import MagSafe3

            self.magnet = MagSafe3(m)
        self.guards = finger_bodies(m, arms, guards_only=True)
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
        self.hold_since = None
        self.contents = None
        if self.part == "key":
            cabinet = self.category == "cabinet"
            self.hinge = m.joint("joint/lock" if cabinet else "joint/lid").qposadr[0]
            if self.key.endswith("-stocked"):
                from .furniture_contents import ContentsGuard

                self.contents = ContentsGuard(m, cabinet, self.dim["interior_mm"])
            self.on_contact = self._check_opening
        elif self.part == "tip":
            self.tip_parts = np.zeros(m.nbody, bool)
            self.tip_parts[[m.body(n).id for n in ("tip", "tab_A", "tab_B")]] = True
            self.external = ~self.tip_parts
            self.external[m.body("bud").id] = False
            self.on_contact = self._check_tip
        else:
            self.on_contact = self._check_handling

    def _record_withdrawal(self, q, pads):
        if pads.all(1).any():
            if np.linalg.norm(q) < 10:
                self.spent_pinched = True
            if self.spent_pinched and q[0] > 77.3:
                self.spent_free = True

    def _check_handling(self, m, d):
        # A lift or pull may finish and be released within one policy tick.
        # Observe these events at the physics rate without granting dwell.
        h = self.counters
        need_part = not (h["lifted"] if self.part == "plug" else h["gripped"])
        need_old = self.key == "jotter-change" and not self.spent_free
        if not (need_part or need_old) or self.starts is None:
            return
        contact = m.geom_bodyid[d.contact.geom]
        if need_part and self._fingers(contact, m.body(self.part).id).all(1).any():
            h["gripped"] = True
            if pose(d, self.part)[0][2] - self.starts[self.part][2] >= 6.0:
                h["lifted"] = True
        if need_old:
            pads = self._fingers(contact, m.body("spent").id)
            if pads.any():
                self._record_withdrawal(sep(d, "spent", self.mate)[0], pads)

    def _check_opening(self, m, d):
        # An interruption shorter than an actuator sample still breaks a hold.
        if d.qpos[self.hinge] < np.deg2rad(40.0):
            self.hold_since = None
        if self.contents is not None:
            self.contents.observe(m, d)

    def _fingers(self, contact, bid):
        tags = contact[np.any(contact == bid, axis=1)].reshape(-1)
        return np.isin(self.padset, tags).reshape(-1, 2)

    def _tip_free(self, contact):
        a, b = contact.T
        return not np.any((self.tip_parts[a] & self.external[b]) | (self.tip_parts[b] & self.external[a]))

    def _check_tip(self, m, d):
        if self.hold_since is None:
            return
        # After mj_step, contacts and poses belong to the start of the
        # integration step, slide positions to the end. Either can break a hold.
        contact = m.geom_bodyid[d.contact.geom]
        if (not self._tip_free(contact)
                or not self._fingers(contact, m.body("bud").id).all(1).any()
                or pose(d, "tip")[0][2] - self.starts["tip"][2] <= 6.0
                or not _tip_fit(d, *sep(d, "tip", "bud"))[0]):
            self.hold_since = None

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
            return self._fingers(contact, m.body(n).id)

        def clear(name, pads):
            if pads.any():
                return False
            if not self.guards:
                return True
            bodies = contact[np.any(contact == m.body(name).id, axis=1)]
            return self.guards.isdisjoint(bodies.ravel())

        pads = fingers(o)
        h = self.counters
        h["gripped"] |= bool(np.any(pads.all(1)))
        h["lifted"] |= bool(np.any(pads.all(1)) and dz >= 6.0)
        released = clear(o, pads)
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
            opened = np.rad2deg(d.qpos[self.hinge])
            depth = self.dim["shoulder"]
            ok = h["lifted"] and depth - 0.9 < u[0] < depth + 0.35 and off < 0.50 and axis < 3.0
            h["mated"] |= bool(ok)
            h["turned"] |= bool(h["mated"] and r >= 80.0 and ok)
            metrics.update(rotor_deg=r, open_deg=opened, depth_mm=u[0], goal_mm=depth)
            if cab:
                metrics["bolt_mm"] = -1000.0 * d.joint("joint/bolt").qpos[0]
            gate = h["turned"] and opened >= 40.0
            if self.contents is not None:
                self.contents.observe(m, d)
                metrics.update(
                    contents_retained=self.contents.retained.tolist(),
                    contents_off_desk=self.contents.off_desk.tolist(),
                )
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
                self._record_withdrawal(q, touch_old)
                old = self.spent_free and dist >= 85.0 and clear("spent", touch_old)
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
            no_external_contact = self._tip_free(contact)
            holding_bud = fingers("bud").sum(1)
            bud_grip = bool(np.any(holding_bud == 2))
            h["gripped"] |= bud_grip
            h["lifted"] |= bool(bud_grip and pose(d, "bud")[0][2] - self.starts["bud"][2] > 6.0)
            aligned, clips = _tip_fit(d, u, R)
            ok = h["gripped"] and aligned
            h["mated"] |= bool(ok)
            metrics.update(
                no_external_contact=no_external_contact,
                clip_mm=clips,
                depth_mm=2.77 - u[0],
                goal_mm=2.77,
                bud_lift_mm=pose(d, a)[0][2] - self.starts[a][2],
                holding_bud=holding_bud,
            )
            gate = ok and h["lifted"] and released and bud_grip and dz > 6.0 and no_external_contact

        if o in ("key", "tip"):
            # The first qualifying sample establishes time zero. Round away only
            # sub-nanosecond clock drift on the 0.5 ms integration grid.
            if not gate:
                self.hold_since = None
            elif self.hold_since is None:
                self.hold_since = d.time
            self.hold = round(d.time - self.hold_since, 9) if gate else 0.0
            if o == "key":
                metrics["open_hold_s"] = self.hold
            success = self.hold >= (0.30 if o == "key" else 0.24)
            if self.contents is not None:
                success = success and self.contents.retained.all() and self.contents.off_desk.all()
        else:
            self.hold = self.hold + dt if gate else 0.0
            success = gate and self.hold >= 0.24 - 1e-10
        return dict(**metrics, **h, hold_s=self.hold, success=bool(success))
