"""Small part isolates shared by the indexed mesh review and wire renderer.

These views have no effect on the geometry or the material renders.
They reuse the same camera and choose by label *within* a body/zone.
"""

GROUPS = {
    "mac-mag": [
        ("tip", "probe", ["pogo 2", "guide 2"]),
        ("socket", "land", ["mag+0/entry bevel", "mag+0/recess", "mag+0/island"]),
    ],
    "mac-usb": [
        ("tip", "sleeve", ["plug shell"]),
        ("socket", "insert", ["usb+0/insulator", "usb+0/contact array"]),
    ],
    "p52": [
        ("tip", "liner", ["yellow lip", "ID contact"]),
        ("socket", "receiver", ["sense sleeve", "sense return", "fork 1", "fork -1"]),
    ],
    "x230": [
        ("tip", "tubular", ["round outer contact", "inner contact", "ID contact"]),
        ("socket", "center", ["pin receiver", "socket post", "spring 0", "spring 1", "spring 2"]),
    ],
    "jotter": [
        ("thread", "male-helix", ["external helix"]),
        ("female", "female-helix", ["internal helix"]),
    ],
    "cabinet": [("slot", "entry", ["bevelled entry face", "entry ramp"])],
    "chest": [("slot", "entry", ["bevelled entry face", "entry ramp"])],
    "pods": [
        ("nozzle", "flange", ["oval snap flange"]),
        ("ring", "snap-ring", ["inner ring", "ring seat", "elastic tooth"]),
    ],
}


def selected(part, view):
    allowed = view["select"]
    if (
        allowed
        and part["body"] + ":" + part["zone"] not in allowed
        and part["body"] + ":*" not in allowed
    ):
        return False
    return not view.get("labels") or part["label"] in view["labels"]


def details(info):
    views = {a["name"]: a for a in info["views"]}
    extra = []
    for base, name, labels in GROUPS.get(info["model"], []):
        v = dict(views[base], name=name, labels=labels, same_as=base)
        seen = {p["label"] for p in info["parts"]["surface"] if selected(p, v)}
        if seen != set(labels):
            raise ValueError((name, seen, labels))
        if name == "probe":
            size = next(
                p["bounds"]
                for p in info["parts"]["surface"]
                if selected(p, v) and p["label"] == "pogo 2"
            )
            v.update(
                center=[(x + y) * 0.5 for x, y in zip(*size)], span=1.42, eye=[0.88, -0.785, 0.405]
            )
        extra.append(v)
    return extra
