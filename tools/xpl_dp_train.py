"""Train XPolicyLab DP with the same episode split as MILLI ACT. Run in policy/DP."""
import argparse
from copy import copy
import hashlib
import json
from pathlib import Path
import sys

import cv2
import h5py
import hydra
import numpy as np
from omegaconf import OmegaConf
import torch
import yaml
import zarr

from XPolicyLab.utils.checkpoint_resolver import build_run_dir_name
from XPolicyLab.utils.process_data import decode_image_bit, get_action_dim
from check_xpl_data import FIELDS, require

sys.path.insert(0, str(Path.cwd()))
from diffusion_policy.common.replay_buffer import ReplayBuffer
from diffusion_policy.common.sampler import SequenceSampler
from diffusion_policy.dataset.robot_image_dataset import RobotImageDataset
from diffusion_policy.workspace.robotworkspace import RobotWorkspace


class MilliDataset(RobotImageDataset):
    """Upstream reserves only one validation episode and fits on all trajectories."""

    def __init__(self, split, window_stride, zarr_path, horizon, pad_before, pad_after, batch_size,
                 seed, val_ratio, max_train_episodes):
        # Upstream unconditionally pins CPU buffers even on CPU-only machines.
        # Keep its sampler and batch layout but allocate ordinary CPU tensors.
        self.replay_buffer = ReplayBuffer.copy_from_path(
            zarr_path, keys=["head_camera", "left_camera", "right_camera", "state", "action"])
        self.horizon, self.pad_before, self.pad_after = horizon, pad_before, pad_after
        self.train_mask = np.arange(self.replay_buffer.n_episodes) < split
        self.train_end = int(self.replay_buffer.episode_ends[split - 1])
        self.window_stride = window_stride
        self.sampler = SequenceSampler(self.replay_buffer, horizon, pad_before,
                                       pad_after, episode_mask=self.train_mask)
        self.sampler.indices = self.sampler.indices[::window_stride]
        self.batch_size = batch_size
        self.buffers = {k: np.empty((batch_size, horizon, *v.shape[1:]), dtype=v.dtype)
                        for k, v in self.replay_buffer.items()}
        self.buffers_torch = {k: torch.from_numpy(v) for k, v in self.buffers.items()}

    def get_validation_dataset(self):
        val = super().get_validation_dataset()
        val.sampler.indices = val.sampler.indices[::self.window_stride]
        return val

    def get_normalizer(self, **kwargs):
        train = copy(self)
        train.replay_buffer = {k: self.replay_buffer[k][:self.train_end] for k in ("state", "action")}
        return RobotImageDataset.get_normalizer(train, **kwargs)


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as src:
        for block in iter(lambda: src.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf8")


def verify(raw, processed, task):
    encoded = (raw / "manifest.json").read_bytes()
    manifest = json.loads(encoded)
    rows = manifest["episodes"]
    combined = rows + manifest["held_out"]
    require(len(rows) >= 5 and len(rows) < len(combined), "insufficient episodes")
    require(manifest["config"] == "milli_dual6" and manifest["frequency"] == 10, "wrong embodiment or frequency")
    require(not task or manifest["task"] == task, "task mismatch")
    for key in ("seed", "layout_id"):
        require(len({row[key] for row in combined}) == len(combined), f"repeated {key}")
    root = zarr.open_group(str(processed), mode="r")
    expected_ends = np.cumsum([row["frames"] for row in rows])
    np.testing.assert_array_equal(root["meta/episode_ends"][:], expected_ends)
    data = root["data"]
    cameras = dict(cam_head="head_camera", cam_left_wrist="left_camera", cam_right_wrist="right_camera")
    for key in cameras.values():
        require(data[key].shape == (expected_ends[-1], 3, 240, 320) and data[key].dtype == np.uint8,
                f"wrong RGB geometry for {key}")
    for key in ("state", "action"):
        require(data[key].shape == (expected_ends[-1], 14) and data[key].dtype == np.float32, f"wrong {key}")
    start = 0
    for i, row in enumerate(rows):
        path = raw / "data" / f"episode_{i:07d}.hdf5"
        require(row["sha256"] == sha(path), f"raw trajectory changed: {path}")
        end = int(expected_ends[i])
        with h5py.File(path, "r") as src:
            require(src.attrs["seed"] == row["seed"] and src.attrs["layout_id"] == row["layout_id"],
                    f"metadata mismatch: {path}")
            for key in ("state", "action"):
                actual = data[key][start:end]
                require(np.isfinite(actual).all(), f"nonfinite {key}: {path}")
                for field, cols in FIELDS.items():
                    np.testing.assert_array_equal(actual[:, cols], src[key][field][:].astype(np.float32))
            for cam, key in cameras.items():
                expected = decode_image_bit(src[f"vision/{cam}/colors"][0])
                rgb = cv2.resize(expected, (320, 240), interpolation=cv2.INTER_AREA)
                np.testing.assert_array_equal(data[key][start], rgb.transpose(2, 0, 1))
        start = end
    require((raw / "manifest.json").read_bytes() == encoded, "manifest changed during verification")
    return manifest, hashlib.sha256(encoded).hexdigest()


def config(args, processed, dim, split):
    with hydra.initialize_config_dir(version_base=None, config_dir=str(Path("diffusion_policy/config").resolve())):
        cfg = hydra.compose(config_name="robot_dp", overrides=[
            f"bench_name={args.bench_name}", f"task.name={args.ckpt_name}", "setting=milli_dual6",
            f"task.shape_meta.action.shape=[{dim}]", f"+task.shape_meta.obs.agent_pos={{shape:[{dim}],type:low_dim}}",
            "+task.shape_meta.obs.left_cam={shape:[3,240,320],type:rgb}",
            "+task.shape_meta.obs.right_cam={shape:[3,240,320],type:rgb}",
            "task.dataset._target_=xpl_dp_train.MilliDataset", f"+task.dataset.split={split}",
            f"+task.dataset.window_stride={args.window_stride}", f"training.device={args.device}",
            "training.resume=false", f"training.seed={args.seed}", "logging.mode=disabled",
            f"training.num_epochs={args.epochs}", f"training.checkpoint_every={args.epochs}",
            f"dataloader.batch_size={args.batch_size}", f"val_dataloader.batch_size={args.batch_size}",
            "training.lr_warmup_steps=10", "policy.down_dims=[64,128,256]",
            "policy.obs_encoder.resize_shape=[96,128]", "policy.num_inference_steps=20",
        ])
        cfg.task.dataset.zarr_path = str(processed)
        OmegaConf.resolve(cfg)
    return cfg


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--bench_name", choices=["MILLI"], default="MILLI")
    p.add_argument("--ckpt_name", required=True)
    p.add_argument("--task_name")
    p.add_argument("--verify_only", action="store_true")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--epochs", type=int, default=1)
    p.add_argument("--batch_size", type=int, default=8)
    p.add_argument("--device", choices=["cpu", "cuda:0"], default="cuda:0")
    p.add_argument("--window_stride", type=int, help="Sample every Nth window, default CPU=8, CUDA=1")
    args = p.parse_args()
    if args.window_stride is None:
        args.window_stride = 8 if args.device == "cpu" else 1
    require(args.window_stride >= 1, "window_stride must be positive")
    require(args.epochs >= 1 and args.batch_size >= 1, "invalid training schedule")
    deploy = yaml.safe_load(Path("deploy.yml").read_text())
    deploy.update(bench_name=args.bench_name, ckpt_name=args.ckpt_name, seed=args.seed,
                  env_cfg_type="milli_dual6", action_type="joint", checkpoint_num=args.epochs, eval_batch=False)
    root = Path("checkpoints") / build_run_dir_name(deploy)
    if root.exists() and not args.verify_only:
        raise FileExistsError(f"refusing to overwrite {root}")
    raw = Path("../../../data") / args.bench_name / args.ckpt_name / deploy["env_cfg_type"]
    processed = Path("data") / (build_run_dir_name(deploy, include_seed=False) + ".zarr")
    manifest, digest = verify(raw, processed, args.task_name)
    if args.verify_only:
        print(json.dumps(dict(verified=True, manifest_sha256=digest, episodes=len(manifest["episodes"]),
                              processed_dir=str(processed.resolve()))))
        return
    deploy["task_name"] = manifest["task"]
    dim = get_action_dim(deploy["env_cfg_type"], deploy["action_type"])
    seeds = [r["seed"] for r in manifest["episodes"]]
    split = len(seeds) * 4 // 5
    for rows in (manifest["episodes"][:split], manifest["episodes"][split:]):
        require(sum(row["frames"] for row in rows) > (args.batch_size - 1) * args.window_stride, "batch too large for split")
    cfg = config(args, processed, dim, split)
    if args.device != "cpu" and not torch.cuda.is_available():
        raise RuntimeError("DP training requires a GPU allocation")
    torch.set_float32_matmul_precision("high")
    root.mkdir(parents=True, exist_ok=False)
    workspace = RobotWorkspace(cfg, output_dir=str(root.resolve()))
    (root / "deploy.yml").write_text(yaml.safe_dump(deploy, sort_keys=False))
    run = dict(**{**vars(args), "task_name": manifest["task"]}, manifest_sha256=digest, train_seeds=seeds[:split], val_seeds=seeds[split:],
               held_out_seeds=[r["seed"] for r in manifest["held_out"]], gpu=None if args.device == "cpu" else torch.cuda.get_device_name(0),
               torch=str(torch.__version__), processed_dir=str(processed.resolve()),
               parameters=sum(t.numel() for t in workspace.model.parameters()))
    save(root / "train.json", run)
    print(f"Training {root} on {run['gpu'] or args.device}", flush=True)
    workspace.run()
    if workspace._saving_thread is not None:
        workspace._saving_thread.join()
    weights = root / f"{args.epochs}.ckpt"
    metrics = [json.loads(line) for line in (root / "logs.json.txt").read_text().splitlines()]
    require(len(metrics) == workspace.global_step and "val_loss" in metrics[-1]
            and all(np.isfinite(list(row.values())).all() for row in metrics), "invalid training metrics")
    save(root / "complete.json", dict(epoch=args.epochs, steps=workspace.global_step,
                                      weights=weights.name, sha256=sha(weights), final=metrics[-1]))
    print(f"Saved {weights.resolve()}", flush=True)


if __name__ == "__main__":
    main()
