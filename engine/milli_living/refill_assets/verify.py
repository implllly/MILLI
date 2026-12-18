"""Optional, offline CAD record audit. The source is never executed."""

import argparse
import re
from hashlib import sha256
from pathlib import Path


def read(path):
    import pyarrow.parquet as pq

    rows = []
    for batch in pq.ParquetFile(path).iter_batches(
        columns=["thingiverse_id", "creator_name", "license", "scad"]
    ):
        rows.extend(row for row in batch.to_pylist() if row["thingiverse_id"] == 1460520)
    if len(rows) != 1:
        raise ValueError("Missing or ambiguous source record")
    data = rows[0]
    if data["creator_name"] != "Cameron187" or data["license"] != "Creative Commons - Attribution":
        raise ValueError("Source attribution mismatch")
    code = data["scad"]
    if sha256(code.encode()).hexdigest() != (
        "67ccb88ff3d6a9ab936c0716c6e0b66730054293c2e05d6210945ffb37c43fee"
    ):
        raise ValueError("Source digest mismatch")
    result = {}
    for key in (
        "FaceWidth",
        "Pen_Height",
        "Tolerance",
        "Ink_Tip_Length",
        "Ink_Stick_Length",
        "Ink_Tip_Diameter",
        "Ink_Stick_Diameter",
    ):
        match = re.search(r"(?m)^\s*" + key + r"\s*=\s*([\d.]+)(\s*\+\s*Tolerance)?\s*;", code)
        if match is None or bool(match.group(2)) != key.endswith("Diameter"):
            raise ValueError("Unexpected assignment for " + key)
        result[key] = float(match.group(1))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path)
    print(read(parser.parse_args().snapshot))
