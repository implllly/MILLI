"""Cycles assets in the exact physical link frames, drawn in millimetres."""

from importlib import import_module

PARTS = {
    ("cabinet", "foster"): "cabinet_art",
    ("garment", "simon"): "shirt_art",
    ("remote", "ir-aa"): "remote_art",
    ("container", "pet500"): "pet_art",
    ("earpiece", "openearable"): "ear_art",
    ("pouch", "single"): "zip_art",
    ("chest", "drlex200"): "lock_art",
}


def build(layout):
    objects = layout["objects"]
    spec = objects[0]
    if spec.get("frame") == "keyboard":
        import keyboard_art

        keyboard_art.build(objects)
    elif spec.get("pen") == "triangular":
        import pen_art

        pen_art.build(spent=spec.get("spent", False))
    elif spec.get("notebook") in ("reform-r2", "reform-r3"):
        import power_art

        power_art.build(spec)
    elif spec.get("plant") == "pothos":
        import planter_art
        import pothos_art

        planter_art.build()
        pothos_art.build(spec["side"], spec["pattern"], spec["colour"])
    else:
        for (key, model), module in PARTS.items():
            if spec.get(key) == model:
                import_module(module).build()
                return
        raise ValueError(f"no domestic asset for {spec!r}")
