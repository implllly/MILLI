"""Upgrade an intact local MILLI LeRobot v2.1 export to a separate v3.0 dataset."""
import argparse
import hashlib
from importlib.metadata import version
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory

os.environ["HF_HUB_OFFLINE"] = os.environ["HF_DATASETS_OFFLINE"] = "1"
os.environ["HF_DATASETS_DISABLE_PROGRESS_BARS"] = "1"

import av
import numpy as np
import pyarrow.parquet as pq
from lerobot.datasets.lerobot_dataset import LeRobotDataset, CODEBASE_VERSION
from lerobot.datasets.v30 import convert_dataset_v21_to_v30 as upgrade


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def verify(old, root, source, info):
    data = LeRobotDataset(root.name, root=root, video_backend="pyav")
    require(data.fps == source["frequency"] and len(data) == source["frames"]
            and data.num_episodes == source["episodes"] and data.meta.info["codebase_version"] == "v3.0",
            "metadata mismatch")
    cameras = set(data.meta.video_keys)
    require(cameras == {"observation.images.cam_high", "observation.images.cam_left_wrist",
                        "observation.images.cam_right_wrist"}, "unexpected camera set")
    vectors = ("observation.state", "action", "index", "frame_index", "timestamp", "episode_index", "task_index")
    old_tables = sorted((old / "data").rglob("*.parquet"))
    new_tables = sorted((root / "data").rglob("*.parquet"))
    require(len(old_tables) == data.num_episodes, "incorrect number of source tables")
    for key in vectors:
        def values(files):
            return np.array([v for p in files for v in pq.read_table(p, columns=[key])[key].to_pylist()])
        np.testing.assert_array_equal(values(old_tables), values(new_tables))
    offset = samples = 0
    for i, line in enumerate((old / "meta/episodes.jsonl").read_text().splitlines()):
        row = json.loads(line)
        n = row["length"]
        points = {j: data[offset+j] for j in {0, n//2, n-1}}
        for key in cameras:
            path = old / info["video_path"].format(video_key=key, episode_chunk=i // info["chunks_size"],
                                                   episode_index=i)
            count = 0
            with av.open(str(path)) as video:
                for j, frame in enumerate(video.decode(video=0)):
                    count += 1
                    if j in points:
                        item = points[j]
                        require(item["task"] in row["tasks"], "task mismatch")
                        actual = (item[key].permute(1, 2, 0).numpy() * 255).round().astype(np.uint8)
                        np.testing.assert_array_equal(actual, frame.to_ndarray(format="rgb24"))
                        samples += 1
            require(count == n, "source video length mismatch")
        offset += n
    require(offset == len(data), "episode length mismatch")
    return samples


def export(source, out):
    require(CODEBASE_VERSION == "v3.0", "use lerobot==0.4.4 for v3.0")
    if out.exists() or out.is_symlink():
        raise FileExistsError(out)
    if source == out or source in out.parents:
        raise ValueError("destination must be outside source")
    provenance = (source / "milli_provenance.json").read_bytes()
    parent = json.loads(provenance)
    require(parent.get("verified") is True and parent.get("codebase_version") == "v2.1", "unverified source")
    upgrade.validate_local_dataset_version(source)
    info = upgrade.load_info(source)
    out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".lr3-", dir=out.parent) as temp:
        root = Path(temp) / out.name
        # Use the official stages separately. The convenience CLI renames its input.
        data_mb, video_mb = upgrade.DEFAULT_DATA_FILE_SIZE_IN_MB, upgrade.DEFAULT_VIDEO_FILE_SIZE_IN_MB
        upgrade.convert_info(source, root, data_mb, video_mb)
        upgrade.convert_tasks(source, root)
        episodes = upgrade.convert_data(source, root, data_mb)
        videos = upgrade.convert_videos(source, root, video_mb)
        upgrade.convert_episodes_metadata(source, root, episodes, videos)
        samples = verify(source, root, parent, info)
        require((source / "milli_provenance.json").read_bytes() == provenance, "source changed")
        report = {k: parent[k] for k in ("task", "episodes", "frames", "frequency", "manifest_sha256",
                                       "seeds", "held_out_excluded", "units", "sampling", "action_dim", "state_dim")}
        report.update(verified=True, codebase_version=CODEBASE_VERSION, lerobot=version("lerobot"),
                      parent_sha256=hashlib.sha256(provenance).hexdigest(), rgb_samples=samples,
                      videos=len(list((root / "videos").rglob("*.mp4"))), rgb_equal_to_v21=True)
        (root / "milli_provenance.json").write_text(json.dumps(report, indent=2) + "\n")
        if out.exists() or out.is_symlink():
            raise FileExistsError(out)
        root.rename(out)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(export(args.source.resolve(), args.out.absolute()), indent=2))
