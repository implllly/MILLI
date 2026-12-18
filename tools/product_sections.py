"""Take sections of the same triangles as the RGB renderer and collision preview.

No B-rep or smoothing is substituted. Each line comes from crossing two
edges of an indexed triangle. Section coordinates and edge lengths are mm.
"""

import argparse
import json
from pathlib import Path

import numpy as np
from product_regions import details, selected


def region(part, keys):
    return part["body"] + ":" + part["zone"] in keys.split() or part["body"] + ":*" in keys.split()


def edges(v, f):
    # Geometric edge length within each indexed component. Do not weld
    # different pieces such as the two ends of an assembled coupling.
    k = np.vstack([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    a, b = np.unique(np.sort(k, axis=1), axis=0).T
    return np.linalg.norm(v[a] - v[b], axis=1)


def pieces(v, f, axis, value):
    tri = v[f]
    d = tri[:, :, axis] - value
    mask = (d.min(1) <= 0) & (d.max(1) > 0)
    p = tri[mask]
    d = d[mask]
    q = np.roll(p, -1, axis=1)
    z = np.roll(d, -1, axis=1)
    hits = (z > 0) != (d > 0)
    if not np.all(hits.sum(1) == 2):
        raise ValueError("ambiguous section")
    u = p[hits]
    points = u + (q[hits] - u) * (d[hits] / (d[hits] - z[hits]))[:, None]
    return np.delete(points, axis, axis=1).reshape(-1, 2, 2)


def loops(lines):
    if not len(lines):
        return []
    # Section endpoints from adjacent triangles coincide. Build oriented
    # polylines without adjusting the section outline to a parametric curve.
    out = []
    neighbors = {}
    segments = set()
    for p, q in np.round(lines, 7):
        a, b = tuple(p), tuple(q)
        if a == b:
            continue
        tag = tuple(sorted([a, b]))
        if tag in segments:
            continue
        neighbors.setdefault(a, []).append(b)
        neighbors.setdefault(b, []).append(a)
        segments.add(tag)
    while segments:
        a, b = next(iter(segments))
        pts = [a, b]
        segments.discard(tuple(sorted([a, b])))
        while b != pts[0]:
            nodes = [q for q in neighbors[b] if tuple(sorted([q, b])) in segments]
            if not nodes:
                break
            a, b = b, nodes[0]
            segments.remove(tuple(sorted([a, b])))
            pts.append(b)
        if len(pts) > 2:
            out.append(
                dict(points=np.asarray(pts).round(5).tolist(), closed=bool(pts[0] == pts[-1]))
            )
    return out


def planes(name, d):
    def section(label, axis, value, components, box):
        return dict(label=label, axis=axis, value_mm=value, components=components, box=box)

    if name in ("mac-mag", "mac-usb", "x230", "p52"):
        x, rx, ry = {
            "mac-mag": (0.653, 8.56, 2.13),
            "mac-usb": (2.612, 4.78, 2.07),
            "x230": (4.321, 6.37, 6.37),
            "p52": (5.236, 7.64, 4.5),
        }[name]
        parts = [("computer:inlet", 0.0), ("plug:tip", d["usable_depth"])]
        return [
            section("transverse", 0, x, parts, [-rx, -ry, rx, ry]),
            section("axial", 1, 0.0132, parts, [-1.51, -ry, d["usable_depth"] + 1.6, ry]),
        ]
    if name in ("cabinet", "chest"):
        return [
            section(
                "transverse",
                0,
                7.182,
                [("rotor:keyway", 0.0), ("key:teeth key:flank", d["shoulder"] - 0.07)],
                [-4.4, -1.9, 4.4, 1.9],
            )
        ]
    if name == "pods":
        p = [("bud:nozzle", 0.0), ("tip:latch tab_A:* tab_B:* tip:skirt", 0.0)]
        return [
            section("snap", 1, 0.0051, p, [-1.557, 1.99, 0.828, 3.51]),
            section("transverse", 0, -0.6173, p, [-4.54, -3.918, 4.54, 3.918]),
        ]
    if name == "jotter":
        return [
            section(
                "transverse",
                0,
                3.612,
                [("barrel:exit", 0.0), ("cartridge:point", 0.02)],
                [-2.43, -2.43, 2.43, 2.43],
            ),
            section(
                "threads",
                1,
                0.0027,
                [("barrel:coupling", 0.0), ("button_half:coupling", 72.0)],
                [71.97, 3.214, 76.82, 4.584],
            ),
        ]
    raise KeyError(name)


def extract(folder):
    info = json.loads((folder / "manifest.json").read_text(encoding="utf8"))
    profiles = planes(info["model"], info["dimensions_mm"])
    report = {"profile": "triangle-sections-1", "views": {}, "profiles": profiles}
    for layer, parts in info["parts"].items():
        with np.load(folder / (layer + ".npz")) as src:
            array = [(src[f"v{i}"].astype(float), src[f"f{i}"]) for i in range(len(parts))]
        unique = {}
        for view in info["views"] + details(info):
            if view["layer"] != layer:
                continue
            which = [i for i, p in enumerate(parts) if selected(p, view)]
            for i in which:
                if i not in unique:
                    unique[i] = edges(*array[i])
            line = np.concatenate([unique[i] for i in which])
            total = sum(len(array[i][1]) for i in which)
            report["views"][view["name"]] = dict(
                layer=layer,
                selection=view["select"],
                triangles=total,
                piece_ids=which,
                labels=view.get("labels"),
                same_as=view.get("same_as"),
                pieces=len(which),
                edge_count=len(line),
                edge_mm={str(q): float(np.percentile(line, q)) for q in [0, 50, 95, 100]},
                shapes={
                    shape: sum(parts[i]["shape"] == shape for i in which)
                    for shape in ["triangles", "box", "mesh", "cylinder"]
                },
            )
        for plane in profiles:
            paths = []
            for lane, (selection, x) in enumerate(plane["components"]):
                for i, piece in enumerate(parts):
                    if not region(piece, selection):
                        continue
                    v, f = array[i]
                    t, R = info["poses"][piece["body"]]
                    p = (v - np.array(t)) @ np.array(R)
                    p[:, 0] += x
                    cells = loops(pieces(p, f, plane["axis"], plane["value_mm"]))
                    if not cells:
                        continue
                    paths.append(dict(lane=lane, name=piece["label"], loops=cells))
            if len({p["lane"] for p in paths}) != 2:
                raise ValueError((folder, layer, plane["label"]))
            plane[layer] = paths
    (folder / "sections.json").write_text(
        json.dumps(report, ensure_ascii=False, allow_nan=False, separators=(",", ":")),
        encoding="utf8",
    )
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", type=Path)
    parser.add_argument("names", nargs="+")
    args = parser.parse_args()
    for name in args.names:
        r = extract(args.models / name)
        print(
            name,
            {q["label"]: [len(q[k]) for k in ("surface", "contact")] for q in r["profiles"]},
            flush=True,
        )
