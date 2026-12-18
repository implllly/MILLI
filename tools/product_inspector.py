"""Build local triangle buffers for an offline, point-and-measure viewer.

The companion page uses ordinary script elements so it works directly from
disk. Original v/f buffers are transferred losslessly, without mesh reduction.
"""

import argparse
import base64
import json
from pathlib import Path

import numpy as np
from product_regions import details, selected

REGIONS = {
    "mac-mag": ["socket", "tip", "guide", "shell", "pads"],
    "mac-usb": ["socket", "tip", "guide", "shell", "pads"],
    "p52": ["socket", "tip", "guide", "shell"],
    "x230": ["socket", "tip", "guide", "shell"],
    "cabinet": ["blade", "slot", "flute", "profile", "guide"],
    "chest": ["blade", "slot", "flute", "profile", "guide"],
    "jotter": ["nose", "thread", "guide", "thread-contact", "point", "female", "tail"],
    "pods": ["nozzle", "ring", "guide", "clips", "tooth", "hook"],
}


def b64(a, dtype):
    return base64.b64encode(np.ascontiguousarray(a, dtype=dtype)).decode("ascii")


def build(folder):
    info = json.loads((folder / "manifest.json").read_text(encoding="utf8"))
    n = info["model"]
    inventory = json.loads((folder / "sections.json").read_text(encoding="utf8"))["views"]
    shots = {v["name"]: v for v in info["views"] if v["name"] in REGIONS[n]}
    shots.update({v["name"]: v for v in details(info)})
    bodies = {}
    for layer in ["surface", "contact"]:
        with np.load(folder / (layer + ".npz")) as data:
            for key, cam in shots.items():
                if cam["layer"] != layer:
                    continue
                ids = []
                for i, p in enumerate(info["parts"][layer]):
                    if not selected(p, cam):
                        continue
                    tag = layer[0] + str(i)
                    ids.append(tag)
                    if tag in bodies:
                        continue
                    v, f = data[f"v{i}"], data[f"f{i}"]
                    assert len(f) == p["triangles"] and np.isfinite(v).all()
                    assert np.min(f) >= 0 and np.max(f) < len(v) and np.max(f) < 65536
                    assert v.dtype == np.dtype("<f4")
                    bodies[tag] = dict(
                        label=p["label"],
                        body=p["body"],
                        zone=p["zone"],
                        color="contact"
                        if layer == "contact"
                        else ("gold" if p["material"] == "usb_gold" else "surface"),
                        triangles=len(f),
                        v=b64(v, "<f4"),
                        f=b64(f, "<u2"),
                    )
                assert ids == [layer[0] + str(i) for i in inventory[key]["piece_ids"]]
                cam["ids"] = ids
                assert sum(bodies[t]["triangles"] for t in ids) == inventory[key]["triangles"]
    payload = json.dumps(
        dict(name=n, views=shots, pieces=bodies),
        ensure_ascii=False,
        separators=(",", ":"),
        allow_nan=False,
    )
    js = folder / "inspect.js"
    js.write_text(
        "globalThis.MILLI_PACKS[" + json.dumps(n) + "]=" + payload + ";\n", encoding="utf-8"
    )
    print(n, len(bodies), len(shots), js.stat().st_size, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("names", nargs="+", choices=tuple(REGIONS))
    cfg = parser.parse_args()
    for name in cfg.names:
        build(cfg.folder / name)
