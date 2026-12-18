"""Export complete, metre-scale furniture with UVs and a recorded MuJoCo motion clip.

Usage: python tools/product_furniture_glb.py RELEASE OUT cabinet chest
Each RELEASE/name directory holds release-17.json, parts-17.npz and play.json.
The default pose is the free drop. Playing the separate clip begins with the
key aligned for the force trial. There is no generated transition between them.
"""

import argparse
import json
import struct
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))
# isort: split
from milli_living.furniture_grain import SCANS, indexed
from milli_living.modelkit import joined
from milli_living.product_palette import MATERIALS

ASSETS = Path(__file__).resolve().parents[1] / "engine" / "milli_living" / "furniture_assets"


def _tangents(v, f, normal, uv):
    """Mikk-style orthogonal frame for tangent-space normal textures."""
    tri = v[f]
    a, b = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    st = uv[f].astype(float)
    da, db = st[:, 1] - st[:, 0], st[:, 2] - st[:, 0]
    # Weight triangles by their UV area to suppress unstable sliver angles.
    flip = np.sign(da[:, 0] * db[:, 1] - da[:, 1] * db[:, 0])[:, None]

    def collect(x):
        out = np.zeros_like(v)
        for j in range(3):
            np.add.at(out, f[:, j], x * flip)
        return out

    tangent = collect(a * db[:, 1:] - b * da[:, 1:])
    other = collect(b * da[:, 0:1] - a * db[:, 0:1])
    tangent -= (tangent * normal).sum(axis=1, keepdims=True) * normal
    bad = np.linalg.norm(tangent, axis=1) < 1e-13
    axis = np.eye(3)[np.argmin(np.abs(normal[bad]), axis=1)]
    tangent[bad] = np.cross(normal[bad], axis)
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
    sign = np.where((np.cross(normal, tangent) * other).sum(axis=1) < 0.0, -1.0, 1.0)
    return np.column_stack([tangent, sign])


def _lin(hexcode):
    a = np.array(list(bytes.fromhex(hexcode))) / 255.0
    return np.where(a <= 0.04045, a / 12.92, ((a + 0.055) / 1.055) ** 2.4).tolist()


def _align4(data, char=b"\0"):
    return data + char * ((-len(data)) % 4)


class FurnitureGLB:
    def __init__(self, case):
        self.doc = dict(
            asset=dict(
                version="2.0",
                generator="MILLI furniture",
                copyright="Wood • Jenelle van Heerden / Poly Haven, CC0",
            ),
            scene=0,
            scenes=[dict(name=case, nodes=[0])],
            nodes=[],
            meshes=[],
            materials=[],
            images=[],
            textures=[],
            bufferViews=[],
            accessors=[],
            animations=[],
        )
        self.binary = bytearray()
        self.mat = {}
        self.images = {}
        self.faces = 0
        root = Rotation.from_euler("xy", [-90, 90], degrees=True).as_quat()
        self.doc["nodes"].append(
            dict(name="Millimetres converted to metres, Y up", children=[], rotation=root.tolist())
        )

    def blob(self, data, target=None):
        view = dict(buffer=0, byteOffset=len(self.binary), byteLength=len(data))
        if target is not None:
            view["target"] = target
        self.doc["bufferViews"].append(view)
        self.binary.extend(_align4(data))
        return len(self.doc["bufferViews"]) - 1

    def accessor(self, array, kind, *, indices=False, target=None, bounds=False):
        data = np.ascontiguousarray(array, dtype="<u4" if indices else "<f4")
        if not np.isfinite(data).all():
            raise ValueError("Non-finite accessor")
        size = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}[kind]
        data = data.reshape(-1, size)
        row = dict(
            bufferView=self.blob(data.tobytes(), target),
            count=len(data),
            componentType=5125 if indices else 5126,
            type=kind,
        )
        if bounds:
            row.update(min=data.min(axis=0).tolist(), max=data.max(axis=0).tolist())
        self.doc["accessors"].append(row)
        return len(self.doc["accessors"]) - 1

    def texture(self, name):
        if name not in self.images:
            index = len(self.images)
            self.images[name] = index
            ref = self.blob((ASSETS / (name + ".jpg")).read_bytes())
            self.doc["images"].append(dict(name=name, bufferView=ref, mimeType="image/jpeg"))
            self.doc["textures"].append(dict(source=index))
        return dict(index=self.images[name])

    def material(self, key):
        if key not in self.mat:
            colour, rough, metal, _ = MATERIALS[key]
            pbr = dict(
                baseColorFactor=[*_lin(colour), 1.0], metallicFactor=metal, roughnessFactor=rough
            )
            row = dict(name=key, pbrMetallicRoughness=pbr)
            if key in SCANS:
                stem, tint, rough, strength = SCANS[key]
                pbr.update(
                    baseColorTexture=self.texture(stem + "_diff_4k"),
                    baseColorFactor=[*tint, 1.0],
                    metallicRoughnessTexture=self.texture(stem + "_rough_2k"),
                    roughnessFactor=min(1.0, rough * 1.9),
                    metallicFactor=0.0,
                )
                row["normalTexture"] = dict(**self.texture(stem + "_nor_gl_2k"), scale=strength)
            self.mat[key] = len(self.mat)
            self.doc["materials"].append(row)
        return self.mat[key]

    def primitive(self, key, parts):
        v, f = joined([p[:2] for p in parts])
        n = np.vstack([p[2] for p in parts])
        if np.any(np.abs(np.linalg.norm(n, axis=1) - 1.0) > 1e-5):
            raise ValueError(f"Invalid normal on {key}")
        attr = dict(
            POSITION=self.accessor(v * 0.001, "VEC3", target=34962, bounds=True),
            NORMAL=self.accessor(n, "VEC3", target=34962),
        )
        if key in SCANS:
            uv = np.vstack([p[3] for p in parts])
            attr.update(
                TEXCOORD_0=self.accessor(uv, "VEC2", target=34962),
                TANGENT=self.accessor(_tangents(v, f, n, uv), "VEC4", target=34962),
            )
        self.faces += len(f)
        return dict(
            attributes=attr,
            material=self.material(key),
            indices=self.accessor(f, "SCALAR", indices=True, target=34963),
        )

    def assemble(self, records, maps, poses, frames):
        grouped = {}
        for i, (body, title, mat, smooth) in enumerate(records):
            v = maps[f"v{i}"]
            f = maps[f"f{i}"]
            shape = indexed(title, mat, v, f, smooth)
            grouped.setdefault(body, {}).setdefault(mat, []).append(shape)
        clip = dict(name="Aligned key • measured body motion", channels=[], samplers=[])
        times = np.array([f["t"] for f in frames], dtype="f")
        if not np.all(np.diff(times) > 0.0):
            raise ValueError("Unordered time samples")
        timeline = self.accessor(times, "SCALAR", bounds=True)
        for body, parts in grouped.items():
            meshid = len(self.doc["meshes"])
            self.doc["meshes"].append(
                dict(name=body, primitives=[self.primitive(k, v) for k, v in parts.items()])
            )
            p, R = poses[body]
            idx = len(self.doc["nodes"])
            self.doc["nodes"][0]["children"].append(idx)
            self.doc["nodes"].append(
                dict(
                    mesh=meshid,
                    name=body,
                    translation=(np.asarray(p) * 0.001).tolist(),
                    rotation=Rotation.from_matrix(R).as_quat().tolist(),
                )
            )
            points, mats = zip(*(f["poses"][body] for f in frames))
            quats = Rotation.from_matrix(mats).as_quat()
            for i in range(1, len(quats)):
                if quats[i - 1] @ quats[i] < 0:
                    quats[i] *= -1.0
            for path, values, kind in (
                ("translation", np.asarray(points) * 0.001, "VEC3"),
                ("rotation", quats, "VEC4"),
            ):
                sample = len(clip["samplers"])
                clip["samplers"].append(
                    dict(input=timeline, output=self.accessor(values, kind), interpolation="LINEAR")
                )
                clip["channels"].append(dict(sampler=sample, target=dict(node=idx, path=path)))
        self.doc["animations"].append(clip)

    def write(self, dest):
        self.doc["buffers"] = [dict(byteLength=len(self.binary))]
        doc = _align4(json.dumps(self.doc, separators=(",", ":"), allow_nan=False).encode(), b" ")
        size = 28 + len(doc) + len(self.binary)
        with dest.open("wb") as file:
            file.write(struct.pack("<4sIII4s", b"glTF", 2, size, len(doc), b"JSON"))
            file.write(doc)
            file.write(struct.pack("<I4s", len(self.binary), b"BIN\0"))
            file.write(self.binary)
            assert file.tell() == size


def build(folder, dest):
    info = json.loads((folder / "release-17.json").read_bytes())
    motion = json.loads((folder / "play.json").read_bytes())
    output = FurnitureGLB(info["model"])
    with np.load(folder / "parts-17.npz") as maps:
        output.assemble(info["items"], maps, info["settled"]["poses"], motion)
    if output.faces != info["settled"]["surface_triangles"]:
        raise ValueError("Lost faces during glTF export")
    output.write(dest)
    print(dest.name, len(motion), output.faces, dest.stat().st_size, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("names", nargs="+", choices=("cabinet", "chest"))
    cfg = parser.parse_args()
    cfg.out.mkdir(exist_ok=True, parents=True)
    for name in cfg.names:
        build(cfg.root / name, cfg.out / (name + ".glb"))


if __name__ == "__main__":
    main()
