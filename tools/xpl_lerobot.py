"""Write a MILLI joint-control split using the official LeRobot v2.1 dataset API."""
import argparse
import hashlib
from importlib.metadata import version
import json
import os
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory

# This command uses local trajectories only. Never fall back to downloading a dataset.
os.environ["HF_HUB_OFFLINE"] = os.environ["HF_DATASETS_OFFLINE"] = "1"
os.environ["HF_DATASETS_DISABLE_PROGRESS_BARS"] = "1"

import av
import h5py
import numpy as np
import pyarrow.parquet as pq
from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION, LeRobotDataset
from lerobot.datasets.video_utils import encode_video_frames

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from XPolicyLab.utils.process_data import decode_image_bit, get_robot_action_dim_info, pack_robot_state

CAMERAS = {
    "observation.images.cam_high": "cam_head",
    "observation.images.cam_left_wrist": "cam_left_wrist",
    "observation.images.cam_right_wrist": "cam_right_wrist",
}
COLS = [f"{arm}_{q}" for arm in ("left", "right") for q in ("q1", "q2", "q3", "q4", "q5", "q6", "gap")]
VECTORS = {"observation.state": "state", "action": "action"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


class H264Dataset(LeRobotDataset):
    """Only override the default AV1 encoder, unavailable in some PyAV builds."""

    def encode_episode_videos(self, episode_index):
        for key in self.meta.video_keys:
            frames = self._get_image_file_path(episode_index, key, 0).parent
            video = self.root / self.meta.get_video_file_path(episode_index, key)
            encode_video_frames(frames, video, self.fps, vcodec="h264", crf=15, overwrite=True)
            shutil.rmtree(frames)  # Newly generated PNGs inside the private staging directory.
        if episode_index == 0:
            self.meta.update_video_info()


def read_vectors(h5, dims, count):
    result = {}
    for key, field in VECTORS.items():
        obs = {field: {k: v[:] for k, v in h5[field].items()}}
        arr = pack_robot_state(obs, "joint", dims, source_type="dataset", state_type=field)
        require(arr.shape == (count, 14) and np.isfinite(arr).all(), f"invalid {field}")
        result[key] = arr.astype(np.float32)
    return result


def add_episode(dataset, path, row, dims):
    count = row["frames"]
    digest = hashlib.sha256()
    with path.open("rb") as src:
        for block in iter(lambda: src.read(1 << 20), b""):
            digest.update(block)
    require(digest.hexdigest() == row["sha256"], f"changed episode: {path}")
    with h5py.File(path) as h5:
        require(all(h5.attrs[k] == row[k] for k in ("seed", "layout_id")), f"wrong episode: {path}")
        require(h5["additional_info/frequency"][()] == dataset.fps
                and h5.attrs["action_alignment"] == "next_state", f"sampling mismatch: {path}")
        instruction = h5["instruction"].asstr()[()]
        vectors = read_vectors(h5, dims, count)
        images = {key: h5[f"vision/{cam}/colors"] for key, cam in CAMERAS.items()}
        require(instruction.strip() and count > 0 and all(len(v) == count for v in images.values()),
                f"invalid instruction or camera count: {path}")
        for i in range(count):
            frame = {k: v[i] for k, v in vectors.items()}
            frame.update({k: decode_image_bit(v[i]) for k, v in images.items()})
            dataset.add_frame(frame, task=instruction)
    dataset.save_episode()


def verify(root, repo_id, raw, rows, dims):
    # Read via the unmodified official class and independently check all Parquet rows.
    data = LeRobotDataset(repo_id, root=root, video_backend="pyav")
    require(data.meta.info["codebase_version"] == "v2.1" and data.fps == 10
            and data.num_episodes == len(rows) and set(data.meta.video_keys) == set(CAMERAS),
            "invalid LeRobot metadata")
    offset = 0
    errors = []
    for episode, row in enumerate(rows):
        n = row["frames"]
        table = pq.read_table(root / data.meta.get_data_file_path(episode))
        np.testing.assert_array_equal(table["index"].to_numpy(), offset + np.arange(n))
        np.testing.assert_array_equal(table["frame_index"].to_numpy(), np.arange(n))
        np.testing.assert_array_equal(table["episode_index"].to_numpy(), np.full(n, episode))
        np.testing.assert_allclose(table["timestamp"].to_numpy(), np.arange(n) / data.fps, atol=1e-6)
        for key in CAMERAS:
            with av.open(str(root / data.meta.get_video_file_path(episode, key))) as video:
                stream = video.streams.video[0]
                require(stream.frames == n and stream.average_rate == data.fps
                        and (stream.height, stream.width) == (480, 640), f"invalid video: {key}")
        with h5py.File(raw / row["file"]) as h5:
            for key, expected in read_vectors(h5, dims, n).items():
                np.testing.assert_array_equal(np.array(table[key].to_pylist()), expected)
            for i in sorted({0, n // 2, n - 1}):
                item = data[offset + i]
                require(item["task"] == h5["instruction"].asstr()[()], "wrong instruction")
                for key, cam in CAMERAS.items():
                    rgb = decode_image_bit(h5[f"vision/{cam}/colors"][i])
                    actual = item[key].permute(1, 2, 0).numpy() * 255
                    err = float(np.abs(actual - rgb).mean())
                    require(err < 12, f"RGB mismatch at {episode}/{i}/{cam}: MAE {err}")
                    errors.append(err)
        offset += n
    require(len(data) == offset, "LeRobot frame count mismatch")
    return dict(frames=offset, videos=len(rows) * len(CAMERAS), rgb_samples=len(errors),
                max_rgb_mae_255=max(errors), state_dim=14, action_dim=14)


def export(raw, out, limit=None):
    require(CODEBASE_VERSION == "v2.1", "use lerobot==0.3.3 for v2.1")
    if out.exists() or out.is_symlink():
        raise FileExistsError(out)
    manifest_path = raw / "manifest.json"
    content = manifest_path.read_bytes()
    manifest = json.loads(content)
    rows, held = manifest["episodes"], manifest["held_out"]
    require(manifest["config"] == "milli_dual6" and manifest["frequency"] == 10, "unexpected MILLI schema")
    for key in ("layout_id", "seed"):
        require(len({r[key] for r in rows + held}) == len(rows) + len(held), f"split overlap: {key}")
    require(rows and (limit is None or 1 <= limit <= len(rows)), "invalid episode limit")
    rows = rows[:limit]
    dims = get_robot_action_dim_info(manifest["config"])
    features = {key: dict(dtype="float32", shape=(14,), names=COLS) for key in VECTORS}
    features.update({key: dict(dtype="video", shape=(3, 480, 640), names=["channels", "height", "width"])
                     for key in CAMERAS})
    out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".lerobot-", dir=out.parent) as tmp:
        root = Path(tmp) / out.name
        dataset = H264Dataset.create(repo_id=out.name, root=root, fps=manifest["frequency"],
                                     robot_type=manifest["config"], features=features, video_backend="pyav",
                                     image_writer_threads=min(6, max(1, int(os.getenv("SLURM_CPUS_PER_TASK", "2")))))
        try:
            for i, row in enumerate(rows):
                require(row["file"] == f"data/episode_{i:07d}.hdf5" and row["task"] == manifest["task"],
                        f"unexpected manifest entry {i}")
                add_episode(dataset, raw / row["file"], row, dims)
                print(f"Saved episode {i+1}/{len(rows)}", file=sys.stderr, flush=True)
        finally:
            dataset.stop_image_writer()
        checks = verify(root, out.name, raw, rows, dims)
        require(manifest_path.read_bytes() == content, "manifest changed during export")
        result = dict(verified=True, task=manifest["task"], episodes=len(rows), frequency=dataset.fps,
                      lerobot=version("lerobot"), codebase_version=CODEBASE_VERSION,
                      manifest_sha256=hashlib.sha256(content).hexdigest(),
                      seeds=[r["seed"] for r in rows], held_out_excluded=len(held),
                      units=manifest["units"], sampling=manifest["sampling"], **checks)
        (root / "milli_provenance.json").write_text(json.dumps(result, indent=2) + "\n")
        if out.exists() or out.is_symlink():
            raise FileExistsError(out)
        root.rename(out)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw", type=Path, required=True, help="MILLI XPolicyLab export with manifest.json")
    parser.add_argument("--out", type=Path, required=True, help="New local LeRobot dataset directory")
    parser.add_argument("--limit", type=int, help="Export only the first N non-test episodes")
    args = parser.parse_args()
    print(json.dumps(export(args.raw.resolve(), args.out.absolute(), args.limit), indent=2))
