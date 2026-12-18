"""Prepare a local LeRobot v2.1 view for GR00T N1.7 without changing the source."""
import hashlib
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory


POLICY = Path(__file__).resolve().parents[2] / "XPolicyLab/policy/GR00T_N17"
CAMERAS = {"front": "cam_high", "left_wrist": "cam_left_wrist", "right_wrist": "cam_right_wrist"}
ARMS = {"left_arm": {"start": 0, "end": 7}, "right_arm": {"start": 7, "end": 14}}
MODALITY = {
    "state": ARMS, "action": ARMS,
    "video": {k: {"original_key": f"observation.images.{v}"} for k, v in CAMERAS.items()},
    "annotation": {"human.task_description": {"original_key": "task_index"}},
}
# The stored targets are absolute. GR00T computes relative actions during loading.
CONFIG = b'''from gr00t.configs.data.embodiment_configs import register_modality_config
from gr00t.data.embodiment_tags import EmbodimentTag
from gr00t.data.types import ActionConfig, ActionFormat, ActionRepresentation, ActionType, ModalityConfig

arms = ["left_arm", "right_arm"]
milli_dual6_config = {
    "video": ModalityConfig(delta_indices=[0], modality_keys=["front", "left_wrist", "right_wrist"]),
    "state": ModalityConfig(delta_indices=[0], modality_keys=arms),
    "action": ModalityConfig(
        delta_indices=list(range(16)), modality_keys=arms,
        action_configs=[
            ActionConfig(rep=ActionRepresentation.RELATIVE, type=ActionType.NON_EEF,
                         format=ActionFormat.DEFAULT) for _ in arms
        ],
    ),
    "language": ModalityConfig(delta_indices=[0], modality_keys=["annotation.human.task_description"]),
}
register_modality_config(milli_dual6_config, embodiment_tag=EmbodimentTag.NEW_EMBODIMENT)
'''


def require(ok, message):
    if not ok:
        raise ValueError(message)


def fingerprint(source, info):
    """Hash the actual videos and arrays as well as checking the episode layout."""
    digest = hashlib.sha256()
    count = info["total_episodes"]
    for index in range(count):
        fields = dict(episode_index=index, episode_chunk=index // info["chunks_size"])
        paths = [info["data_path"].format(**fields)]
        paths.extend(info["video_path"].format(video_key=v["original_key"], **fields)
                     for v in MODALITY["video"].values())
        for i, name in enumerate(paths):
            file = source / name
            folder = source / ("videos" if i else "data")
            require(file.resolve(strict=True).is_relative_to(folder) and file.is_file()
                    and file.stat().st_size, f"invalid LeRobot file: {name}")
            digest.update(name.encode() + b"\0")
            digest.update(file.stat().st_size.to_bytes(8, "big"))
            with file.open("rb") as stream:
                for chunk in iter(lambda: stream.read(1 << 20), b""):
                    digest.update(chunk)
    return digest.hexdigest()


def prepare_groot(source: Path, target: Path) -> Path:
    source = source.resolve(strict=True)
    require(not target.is_symlink(), "target must be a separate dataset directory")
    target = target.resolve()
    require(not target.is_relative_to(source) and not source.is_relative_to(target), "overlapping datasets")
    for name in ("data", "videos", "meta"):
        require((source / name).is_dir() and not (source / name).is_symlink(), f"invalid source {name}")
    provenance = (source / "milli_provenance.json").read_bytes()
    parent = json.loads(provenance)
    metadata = {k: (source / "meta" / k).read_bytes() for k in
                ("info.json", "episodes.jsonl", "episodes_stats.jsonl", "tasks.jsonl")}
    info = json.loads(metadata["info.json"])
    require(parent["verified"] is True and info["codebase_version"] == parent["codebase_version"] == "v2.1"
            and info["robot_type"] == "milli_dual6" and info["fps"] == parent["frequency"] == 10
            and info["total_episodes"] == parent["episodes"] > 0 and info["total_frames"] == parent["frames"]
            and info["total_videos"] == 3 * parent["episodes"], "expected verified MILLI v2.1 trajectories")
    features = info["features"]
    for key in ("observation.state", "action"):
        names = [f"{side}_{joint}" for side in ("left", "right")
                 for joint in ("q1", "q2", "q3", "q4", "q5", "q6", "gap")]
        require(features[key]["shape"] == [14] and features[key]["names"] == names
                and features[key]["dtype"] == "float32", f"incorrect {key} order")
    require(features["task_index"]["dtype"] == "int64" and all(
        features[v["original_key"]]["dtype"] == "video" for v in MODALITY["video"].values()),
        "missing GR00T camera or task field")
    metadata["modality.json"] = (json.dumps(MODALITY, indent=2) + "\n").encode()
    report = dict(parent, parent_sha256=hashlib.sha256(provenance).hexdigest(),
                  payload_sha256=fingerprint(source, info), config_sha256=hashlib.sha256(CONFIG).hexdigest(),
                  modality_sha256=hashlib.sha256(metadata["modality.json"]).hexdigest())
    record = (json.dumps(report, indent=2) + "\n").encode()
    config = POLICY / "configs/milli_dual6_config.py"
    config.parent.mkdir(exist_ok=True)
    if not config.exists():
        with config.open("xb") as out:
            out.write(CONFIG)
    require(not config.is_symlink() and config.read_bytes() == CONFIG, f"conflicting config: {config}")

    if not target.exists():
        target.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=target.parent) as temp:
            stage = Path(temp) / "dataset"
            (stage / "meta").mkdir(parents=True)
            for name, content in metadata.items():
                (stage / "meta" / name).write_bytes(content)
            for key in ("data", "videos"):
                (stage / key).symlink_to(os.path.relpath(source / key, target), target_is_directory=True)
            (stage / "milli_provenance.json").write_bytes(record)
            stage.rename(target)
    require((target / "milli_provenance.json").read_bytes() == record, "stale GR00T source fingerprint")
    for key in ("data", "videos"):
        link = target / key
        require(link.is_symlink() and link.resolve(strict=True) == source / key, f"wrong {key} link")
    require(not (target / "meta").is_symlink(), "GR00T metadata must be independent")
    for name, content in metadata.items():
        file = target / "meta" / name
        require(not file.is_symlink() and file.stat().st_nlink == 1 and file.read_bytes() == content,
                f"changed GR00T metadata: {name}")
    return target


def generate_statistics(target: Path):
    """Run the vendored GR00T statistics entry point without its optional CLI dependency."""
    import sys
    import numpy as np
    sys.path.insert(0, str(POLICY / "gr00t_n17"))
    from gr00t.data.stats import main as stats
    from gr00t.data.embodiment_tags import EmbodimentTag

    for name in ("stats.json", "relative_stats.json"):
        path = target / "meta" / name
        require(not path.is_symlink() and (not path.exists() or path.stat().st_nlink == 1),
                "statistics must be private")
    stats(target, EmbodimentTag.NEW_EMBODIMENT, str(POLICY / "configs/milli_dual6_config.py"))
    for filename, keys, shape in (("stats.json", ("observation.state", "action"), (14,)),
                                  ("relative_stats.json", ("left_arm", "right_arm"), (16, 7))):
        result = json.loads((target / "meta" / filename).read_bytes())
        for k in keys:
            for metric in ("min", "max", "q01", "q99", "mean", "std"):
                arr = np.asarray(result[k][metric])
                require(arr.shape == shape and np.isfinite(arr).all(), f"bad {filename} {k} {metric}")
    print(f"Verified GR00T 14D absolute and 16 x 7 relative statistics per arm at {target}")


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset-path", type=Path, required=True)
    generate_statistics(parser.parse_args().dataset_path)
