"""Prepare private ABot metadata for a verified MILLI LeRobot v2.1 dataset."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

ABOT = Path(__file__).resolve().parents[2] / "XPolicyLab/policy/Abot_M0/abot_m0"
SCRIPT = ABOT / "scripts/prepare_lerobot_for_abot.py"
REFERENCE = ABOT / "examples/Robotwin/train_files/modality.json"
META = ("info.json", "episodes.jsonl", "episodes_stats.jsonl", "tasks.jsonl")
PROOF = "milli_provenance.json"
SLICES = {"left_joints": (0, 6), "left_gripper": (6, 7),
          "right_joints": (7, 13), "right_gripper": (13, 14)}
VECTORS = {"state": "observation.state", "action": "action"}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load(path):
    return json.loads(path.read_bytes())


def proof(source):
    src = load(source / PROOF)
    info = load(source / "meta/info.json")
    require(src.get("verified") is True and src["codebase_version"] == info["codebase_version"] == "v2.1"
            and info["robot_type"] == "milli_dual6" and src["frequency"] == info["fps"] == 10
            and src["episodes"] == info["total_episodes"] == len(set(src["seeds"]))
            and src["frames"] == info["total_frames"] and len(src["manifest_sha256"]) == 64,
            "expected a verified MILLI LeRobot v2.1 source")
    names = [f"{side}_{q}" for side in ("left", "right") for q in ("q1", "q2", "q3", "q4", "q5", "q6", "gap")]
    for key in VECTORS.values():
        feature = info["features"][key]
        require(feature["dtype"] == "float32" and feature["shape"] == [14] and feature["names"] == names,
                f"unexpected joint order in {key}")
    for cam in ("cam_high", "cam_left_wrist", "cam_right_wrist"):
        key = f"observation.images.{cam}"
        require(info["features"][key]["dtype"] == "video" and (source / "videos/chunk-000" / key).is_dir(),
                f"missing camera {cam}")
    require((source / "data").is_dir(), "source data directory missing")
    return dict(src, source=str(source), parent_sha256=sha(source / PROOF), adapter_sha256=sha(SCRIPT),
                meta_sha256={name: sha(source / "meta" / name) for name in META})


def validate(source, view):
    expected = proof(source)
    meta = view / "meta"
    require(not view.is_symlink() and view.is_dir() and not meta.is_symlink() and meta.is_dir(),
            f"not a private ABot view: {view}")
    for name in ("data", "videos"):
        link = view / name
        require(link.is_symlink() and link.resolve(strict=True) == (source / name).resolve(strict=True),
                f"wrong {name} source")
    for name, digest in expected["meta_sha256"].items():
        path = meta / name
        require(not path.is_symlink() and not path.samefile(source / "meta" / name) and sha(path) == digest,
                f"stale or shared metadata: {name}")
    mapping = meta / "modality.json"
    require(not mapping.is_symlink() and load(mapping) == load(REFERENCE), "ABot modality mismatch")
    require(not (view / PROOF).is_symlink()
            and load(view / PROOF) == dict(expected, modality_sha256=sha(mapping)),
            "ABot source or adapter changed")


def prepare_abot(source: Path, target: Path) -> Path:
    """Create a view once. Reuse it only when the links and metadata still match."""
    source = Path(source).resolve(strict=True)
    target = Path(target)
    require(not target.is_symlink(), "ABot target cannot be a symlink")
    target = target.resolve()
    require(target != source and source not in target.parents, "target must be outside the source")
    if target.exists():
        validate(source, target)
        return target
    record = proof(source)
    target.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".abot-", dir=target.parent) as tmp:
        view = Path(tmp) / "view"
        meta = view / "meta"
        meta.mkdir(parents=True)
        for name in META:
            shutil.copyfile(source / "meta" / name, meta / name)
        for name in ("data", "videos"):
            (view / name).symlink_to(source / name, target_is_directory=True)
        vectors = {branch: {name: dict(start=a, end=b, original_key=key)
                            for name, (a, b) in SLICES.items()} for branch, key in VECTORS.items()}
        mapping = meta / "modality.json"
        mapping.write_text(json.dumps(vectors, indent=2) + "\n", encoding="utf-8")
        subprocess.run([sys.executable, "-B", str(SCRIPT), "--dataset-dir", str(view)],
                       check=True, stdout=subprocess.DEVNULL)
        record["modality_sha256"] = sha(mapping)
        (view / PROOF).write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
        validate(source, view)
        if target.exists() or target.is_symlink():
            raise FileExistsError(target)
        view.rename(target)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--target", type=Path, required=True)
    print(prepare_abot(**vars(parser.parse_args())))
