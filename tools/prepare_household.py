"""Extract measured household geometry from the two pinned CC0 GLB files.

Run: python tools/prepare_household.py REMOTE.glb BOTTLE.glb OUTPUT_DIRECTORY
See remote_assets/SOURCE.md and bottle_assets/README.md for the original files.
Only the specific packed little-endian accessors at the pinned hashes are used.
"""

import argparse
import hashlib
import json
import struct
from pathlib import Path

import numpy as np

REMOTE = "de58901776cd9443667cbf8ed612ad7bcca1879fa118f1a2484d31edc534199d"
PET = "99fb4f298811913091db98695caf9326ae1887a475f54ec2bf6726ba35fa2552"


def shapes(path, expected):
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != expected:
        raise ValueError(f"Unexpected source: {path}")
    magic, version, size, n, kind = struct.unpack_from("<4sIII4s", data, 0)
    assert (magic, version, size, kind) == (b"glTF", 2, len(data), b"JSON")
    doc = json.loads(data[20 : 20 + n])
    raw = memoryview(data)[28 + n :]
    assert doc["nodes"][-1]["extras"]["license"] == "CC0-1.0"
    assert all(
        not {"matrix", "translation", "rotation", "scale"}.intersection(node)
        for node in doc["nodes"]
    )

    def read(index):
        row = doc["accessors"][index]
        buf = doc["bufferViews"][row["bufferView"]]
        dtype = {5126: "<f4", 5123: "<u2", 5125: "<u4", 5121: "u1"}[row["componentType"]]
        stride = {"SCALAR": 1, "VEC3": 3}[row["type"]]
        assert (
            buf.get("byteStride", np.dtype(dtype).itemsize * stride)
            == np.dtype(dtype).itemsize * stride
        )
        off = buf.get("byteOffset", 0) + row.get("byteOffset", 0)
        return np.frombuffer(raw, dtype=dtype, count=stride * row["count"], offset=off).reshape(
            -1, stride
        )

    for mesh in doc["meshes"]:
        (prim,) = mesh["primitives"]
        v = read(prim["attributes"]["POSITION"]).astype(float) * 1000.0
        faces = read(prim["indices"]).reshape(-1, 3)
        yield mesh["name"], v, faces


def indexed(v, t):
    # Rejoin the original seams shared by differently shaded triangles.
    p, f = np.unique(v[t].reshape(-1, 3).round(5), axis=0, return_inverse=True)
    return p.astype("<f4"), f.reshape(-1, 3).astype("<i4")


def remote(path):
    meshes = {}
    key_bounds = []
    for name, v, t in shapes(path, REMOTE):
        x, h, z = v.T
        # Face down. The battery tray is 44 mm aft of centre. Its rim
        # coincides with the back of the case at Z=15.
        p = np.column_stack((z + 44.0, -x, 15.0 - h))
        if name == "Body":
            np.testing.assert_allclose(np.ptp(p, axis=0), [175.0, 46.0, 17.0], atol=0.0001)
            continue  # Rebuild the case with a working battery opening.
        a, b = indexed(p, t)
        meshes[name + "_v"] = a
        meshes[name + "_f"] = b
        if name in ("IR window", "Rubber key mat", "Direction ring"):
            continue
        # The rounded key meshes are concatenated copies of a 216-vertex
        # primitive. The two single round keys use their own topology.
        for g in p.reshape(-1, 216, 3) if len(p) > 900 or len(p) == 648 else (p,):
            lo, hi = g.min(0), g.max(0)
            key_bounds.append([*((lo + hi) * 0.5), *(hi - lo)])
    assert len(key_bounds) == 35
    meshes["buttons_mm"] = np.round(key_bounds, 4).astype("<f8")
    return meshes


def bottle(path):
    parts = {k: (v, t) for k, v, t in shapes(path, PET)}
    v, t = parts["PET bottle body"]
    feet = v[v[:, 1] < 0.001, ::2]
    assert len(feet) == 5
    np.testing.assert_allclose(np.linalg.norm(feet, axis=1), 17.875, atol=0.0001)
    # Keep both PET walls from the five feet to the last shoulder ring.
    # The original smooth neck is replaced by a working BOSL2 PCO 1881.
    keep = v[t, 1].max(axis=1) < 178.01
    x, h, z = v.T
    a, b = indexed(np.column_stack((x, -z, h - 203.0)), t[keep])
    assert len(b) == 7800
    np.testing.assert_allclose(np.ptp(a, axis=0), [65.0, 65.0, 178.0], atol=0.0001)
    label = parts["Wrap label, blank"][0]
    np.testing.assert_allclose(np.ptp(label, axis=0), [64.3, 57.0, 64.3], atol=0.0001)
    return {"v": a, "f": b}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for k in ("remote", "bottle", "output"):
        parser.add_argument(k, type=Path)
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    for name, part in (("keypad", remote(args.remote)), ("shell", bottle(args.bottle))):
        with (args.output / (name + ".npz")).open("xb") as stream:
            np.savez_compressed(stream, **part)
        print(name, len(part), "arrays")


if __name__ == "__main__":
    main()
