"""Verify source material for the alternate Framework USB-C design.

No downloads and no simulation.  The local KiCad mesh is always verified.
Pass original STEP files for optional, pinned OpenCascade measurements.
"""

import argparse
import hashlib
import io
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
KICAD = "77eeb621b4ba9674d0302e202ed2fdef8d211e4c6674ccf03e27d22f3d663cfc"
LAPTOP = "19778e9a7c8f229451922b42717647c7cf9f4a7ef05a09a36c368d4480127f31"
BREAKOUT = "3b02df4a75821a9fc4d926a50b21af70d455752270cc9764eefd0d40e09c3d40"


def checked(path, digest):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError(f"{path}: expected SHA-256 {digest}")
    return io.BytesIO(raw)


def envelope(lo, hi, expected):
    size = np.subtract(hi, lo)
    # CAD extraction reproducibility only. This is not a mating tolerance.
    np.testing.assert_allclose(size, expected, atol=0.001, rtol=0)
    return np.round(size.astype(float), 4).tolist()


def cad(path, laptop):
    raw = checked(path, LAPTOP if laptop else BREAKOUT)
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_Reader
    from OCP.TopAbs import TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer

    rd = STEPControl_Reader()
    if rd.ReadStream("source.stp", raw) != IFSelect_RetDone or not rd.TransferRoots():
        raise ValueError(f"{path}: failed to transfer STEP roots")
    it = TopExp_Explorer(rd.OneShape(), TopAbs_SOLID)
    extents = []
    while it.More():
        bounds = Bnd_Box()
        BRepBndLib.AddOptimal_s(it.Current(), bounds)
        extents.append(bounds.Get())
        it.Next()
    target = 107 if laptop else 3
    if len(extents) != target:
        raise ValueError(f"expected {target} solids, got {len(extents)}")
    a = np.asarray(extents)
    lo, hi = a[:, :3], a[:, 3:]
    if laptop:
        dims = envelope(lo.min(0), hi.max(0), [296.63, 18.45, 228.98])
        sizes = hi - lo
        cards = np.all(np.isclose(sizes, [30.0, 6.8, 30.0], atol=0.001, rtol=0), axis=1)
        if cards.sum() != 4:
            raise ValueError("expected four expansion card envelopes")
        return dict(
            chassis_xyz_mm=dims,
            card_centres_xyz_mm=np.round(((lo[cards] + hi[cards]) / 2), 4).tolist(),
        )
    return dict(breakout_xyz_mm=envelope(lo.min(0), hi.max(0), [13.97, 23.981, 3.25]))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--laptop", type=Path, help="Framework Laptop 13 CAD.stp")
    p.add_argument("--breakout", type=Path, help="5978 USB-C Plug Breakout.step")
    args = p.parse_args()
    results = {
        "status": "incomplete",
        "missing": [
            "confirmed receptacle location and mating geometry",
            "commercial cable with plug overmould and strain relief",
        ],
    }
    with np.load(
        checked(ROOT / "engine/experiments/h235/usb4105.npz", KICAD), allow_pickle=False
    ) as data:
        v = data["v"]
        results["usb4105_envelope_mm"] = envelope(v.min(0), v.max(0), [8.94, 7.78, 4.26])
    for path, laptop in ((args.laptop, True), (args.breakout, False)):
        if path is not None:
            results.update(cad(path, laptop))
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
