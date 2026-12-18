"""Re-index the five CC BY-SA 3.0 STL drawings without remeshing.
Pass the upstream Scaled200Pct directory. No networking or runtime CAD tool.
"""

import argparse
from hashlib import sha256
from pathlib import Path

import numpy as np

HASHES = {
    "Chest": "135180e4cfd1d1e6138a8897e8eb6c690e0ded1f8814e8d38a658f0eb5dbf72e",
    "Lid": "b2eca3cc7bd77b30253d26c9a997209cf916cceb52c983f8f462c124fd68fcba",
    "Latch_lower": "1541e4dd72331b598ae785bbb4e208f533a33211ae6b975b382e085fdddca284",
    "Latch_upper": "5cc795ba15980e5a118a92844c2098181ce001eeb6b0d8a8dce6fc4133b10d35",
    "Key-round": "1b721058a7a0b1128313105575e6a810c546622017aa0f386bb835f0e901d37b",
}
TARGET = Path(__file__).resolve().parents[1] / "engine/milli_living/lock_assets/details.npz"


def convert(source, output):
    arrays = {}
    for stem, digest in HASHES.items():
        raw = (source / f"Size200-{stem}.stl").read_bytes()
        if sha256(raw).hexdigest() != digest:
            raise ValueError(stem + " does not match the drawing")
        dt = np.dtype([("n", "<3f"), ("v", "<9f"), ("a", "<u2")])
        tris = np.frombuffer(raw, dtype=dt, offset=84)["v"].reshape(-1, 3, 3)
        if stem.startswith("Latch"):
            tris = tris[:, ::-1, :][:, :, [0, 2, 1]]
        if stem == "Key-round":
            tris = tris - np.array([21.655043, 1.063725, -0.333402], np.float32)
        v, idx = np.unique(tris.reshape(-1, 3), axis=0, return_inverse=True)
        arrays[stem + "_v"] = v
        arrays[stem + "_f"] = idx.reshape(-1, 3).astype(np.int32)
        print(stem, len(v), "vertices", len(tris), "faces")
    output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(output, **arrays)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--output", type=Path, default=TARGET)
    args = parser.parse_args()
    convert(args.source, args.output)
