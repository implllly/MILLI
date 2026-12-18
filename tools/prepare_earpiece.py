"""Rebuild the OpenEarable 2.0.1 exterior from its original MIT STEP files.

Pass the downloaded enclosure archive. Requires cadquery-ocp and numpy,
not the CadQuery application or a live network. See ear_assets/SOURCE.md.
"""

import argparse
import hashlib
import io
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer

TARGET = Path(__file__).resolve().parents[1] / "engine/milli_living/ear_assets/housing.npz"
HASHES = {
    "front": "9b49a3921ef6c466c60f3d48fce2770ae1446f2a60d26438bccf89a68ac01546",
    "back": "238ddd9d9fe0b22ba814fce88cbf2dd56b905b74be49e072a845deef6a13b174",
}


def elements(root, kind):
    ex = TopExp_Explorer(root, kind)
    while ex.More():
        yield ex.Current()
        ex.Next()


def tessellate(root):
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_REVERSED
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    op = BRepMesh_IncrementalMesh(root, 0.018, False, 0.112, False)
    assert op.IsDone()
    v, f = [], []
    for shape in elements(root, TopAbs_FACE):
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(TopoDS.Face_s(shape), loc)
        if tri is None:
            continue
        start = len(v) - 1
        mat = loc.Transformation()
        v.extend(tri.Node(i + 1).Transformed(mat).Coord() for i in range(tri.NbNodes()))
        for j in range(tri.NbTriangles()):
            a, b, c = tri.Triangle(j + 1).Get()
            if shape.Orientation() == TopAbs_REVERSED:
                b, c = c, b
            f.append((a + start, b + start, c + start))
    return np.asarray(v), np.asarray(f)


def prepare(source, target):
    output = {}
    with ZipFile(source) as z:
        for name, digest in HASHES.items():
            key = f"OpenEarable-Enclosure-2.0.1/OpenEarable-{name}-2.0.1.step"
            raw = z.read(key)
            if hashlib.sha256(raw).hexdigest() != digest:
                raise ValueError(key)
            rd = STEPControl_Reader()
            if (
                rd.ReadStream("source.step", io.BytesIO(raw)) != IFSelect_RetDone
                or not rd.TransferRoots()
            ):
                raise ValueError("unreadable STEP")
            v, f = tessellate(rd.OneShape())
            print(name, len(f), "triangles. Bounds (mm)", v.min(0), v.max(0))
            output[name] = v.astype(np.float32)
            output[name + "_f"] = f.astype(np.int32)
    target.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(target, **output)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("archive", type=Path)
    cli.add_argument("--output", type=Path, default=TARGET)
    args = cli.parse_args()
    prepare(args.archive, args.output)
