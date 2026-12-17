"""Check a real --on-demand raw recording. All mutations target a disposable copy."""
import argparse
import json
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory

import h5py
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from runner.capture import ON_DEMAND, check_file, digest
from milli_eval.evidence import Evidence, evidence_files


def reject(folder, reason):
    try:
        check_file(folder)
    except ValueError as exc:
        if reason not in str(exc):
            raise
        print("Rejected:", exc)
        return
    raise AssertionError("accepted modified recording: " + reason)


def verify_recording(source, folder):
    result = json.loads((source / "result.json").read_bytes())
    if result.get("exposure_mode") != ON_DEMAND:
        raise ValueError("expected the raw directory of a recorded --on-demand run")
    summary = check_file(source)
    with np.load(source / "episode.npz", allow_pickle=False) as archive:
        report = json.loads(str(archive["report"]))
        events = json.loads(str(archive["events"]))
    with Evidence() as ev:
        ev.read(source, result, report, events, evidence_files(source))
        if [q["deliveries"] for q in ev.queries] != [e["deliveries"] for e in events]:
            raise AssertionError("input export differs from archived deliveries")
    print("Verified", len(summary["matched_ticks"]), "observations and", len(events), "queries")

    for name in ("launch.json", "interface.json", "report.json", "result.json",
                 "episode.npz", "observations.h5"):
        shutil.copyfile(source / name, folder / name)
    path = folder / "observations.h5"
    rec = result["recording"]

    def rebind():
        # Bypass the outer checksum so a failure actually tests the content.
        rec["sha256"] = digest(path)
        (folder / "result.json").write_text(json.dumps(result), encoding="utf-8")

    def change(key, index, replacement, reason):
        with h5py.File(path, "r+") as f:
            original = f[key][index]
            f[key][index] = replacement
        rebind()
        reject(folder, reason)
        with h5py.File(path, "r+") as f:
            f[key][index] = original

    with h5py.File(path) as f:
        indices = f["data/image_index"][:]
        skipped = np.flatnonzero(indices < 0)
        camera = "data/images/" + rec["cameras"][0]
        pixel = (len(f[camera]) // 2, 0, 0, 0)
        flipped = int(f[camera][pixel]) ^ 1
    if skipped.size:
        change("data/image_index", skipped[0], rec["image_sets"], "sparse image alignment")
    else:
        change("data/image_index", 0, -1, "incomplete sparse observations")
    change("data/image_tick", 0, 1, "sparse image alignment")
    change("data/observations/exposure_s", (0, 0), -1., "logical exposure clock")
    change("data/query_tick", 0, 1, "query history")
    change("meta/events", (), "[]", "query history")
    change("data/terminated", -1, not bool(report["metrics"].get("fault")), "episode boundary")
    change("audit/observation_digests", len(indices) // 2, b"0"*64, "history")
    change(camera, pixel, flipped, "sensor readback")
    rec["image_sets"] += 1
    rebind()
    reject(folder, "capture summary")
    rec["image_sets"] -= 1
    rebind()
    check_file(folder)
    print("Restored copy verified. Source unchanged.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    with TemporaryDirectory() as tmp:
        verify_recording(parser.parse_args().source, Path(tmp))
