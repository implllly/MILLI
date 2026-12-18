"""Train the upstream XPolicyLab ACT policy on its processed MILLI episodes."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import pickle
import time

import numpy as np
import torch
from torch.utils.data import DataLoader
import yaml

from XPolicyLab.policy.ACT.detr.act_policy import ACTPolicy
from XPolicyLab.policy.ACT.utils import EpisodicDataset, get_norm_stats, set_seed
from XPolicyLab.utils.checkpoint_resolver import build_run_dir_name
from XPolicyLab.utils.process_data import get_action_dim


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf8")


def checksum(path):
    sha = hashlib.sha256()
    with path.open("rb") as src:
        for block in iter(lambda: src.read(1 << 20), b""):
            sha.update(block)
    return sha.hexdigest()


@torch.inference_mode()
def validate(model, batches):
    """Evaluate the inference path (zero latent) on identical windows each epoch."""
    model.eval()
    error, count = 0., 0
    for rgb, qpos, target, pad in batches:
        pred = model(qpos, rgb)
        n = pred.size(1)
        mask = ~pad[:, :n]
        error += (pred - target[:, :n]).abs()[mask].sum().item()
        count += mask.sum().item() * pred.size(2)
    return error / count


def verified_dataset(cfg):
    """Load precisely the manifest and ACT directory that passed conversion checks."""
    dataset = Path(cfg["bench_name"]) / cfg["ckpt_name"]
    raw = Path("../../../data") / dataset / cfg["env_cfg_type"]
    encoded = (raw / "manifest.json").read_bytes()
    manifest = json.loads(encoded)
    digest = hashlib.sha256(encoded).hexdigest()
    check = json.loads((raw / "validation.json").read_text())
    n = len(manifest["episodes"])
    if (check.get("verified") is not True or check.get("manifest_sha256") != digest
            or check.get("task") != manifest["task"] or check.get("episodes") != n):
        raise ValueError("MILLI manifest is unverified or changed since validation")

    source = json.loads(Path("TASK_CONFIGS.json").read_text())[build_run_dir_name(cfg, include_seed=False)]
    if n < 5 or source["num_episodes"] != n or source["camera_names"] != cfg["camera_names"]:
        raise ValueError("ACT task configuration does not match converted data")
    data_dir = Path(source["dataset_dir"]).resolve(strict=True)
    expected = Path("processed_data") / dataset / f"{cfg['env_cfg_type']}-{cfg['action_type']}"
    if check.get("processed_dir") != str(data_dir) or data_dir != expected.resolve(strict=True):
        raise ValueError("ACT training directory differs from the verified dataset")
    return manifest, digest, data_dir


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--bench_name", choices=["MILLI"], default="MILLI")
    p.add_argument("--ckpt_name", required=True)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--epochs", type=int, default=32)
    p.add_argument("--batch_size", type=int, default=4)
    p.add_argument("--chunk_size", type=int, default=10)
    args = p.parse_args()
    if min(args.epochs, args.chunk_size, args.batch_size) < 1:
        p.error("positive epochs, batch and chunk sizes required")
    cfg = yaml.safe_load(Path("deploy.yml").read_text())
    cfg.update(bench_name=args.bench_name, ckpt_name=args.ckpt_name, seed=args.seed,
               env_cfg_type="milli_dual6", action_type="joint", chunk_size=args.chunk_size,
               num_epochs=args.epochs, lr=1e-4, hidden_dim=256, dim_feedforward=1024, device="cuda:0")
    name = build_run_dir_name(cfg)
    root = Path("checkpoints") / name
    manifest, manifest_sha256, data_dir = verified_dataset(cfg)
    n = len(manifest["episodes"])
    dim = get_action_dim(cfg["env_cfg_type"], cfg["action_type"])
    cfg.update(action_dim=dim, task_name=manifest["task"], ckpt_dir=str(root.resolve()))
    os.environ["ACT_ACTION_DIM"] = str(dim)
    if not torch.cuda.is_available():
        raise RuntimeError("ACT training requires a GPU allocation")
    print(f'Training {name} on {torch.cuda.get_device_name(0)} torch={torch.__version__}', flush=True)
    set_seed(args.seed)
    torch.set_float32_matmul_precision("high")
    # The first 80% are the only trajectories used for normalization and gradients.
    split = n * 4 // 5
    stats, _ = get_norm_stats(data_dir, split)
    longest = max(row["frames"] for row in manifest["episodes"])
    width = max(longest, args.chunk_size)
    def dataset(ids):
        return EpisodicDataset(ids, data_dir, cfg["camera_names"], stats, width)
    train = DataLoader(dataset(range(split)), batch_size=args.batch_size, shuffle=True,
                       num_workers=2, persistent_workers=True, pin_memory=True)
    val = DataLoader(dataset(range(split, n)), batch_size=args.batch_size, shuffle=False)
    # The stock dataset draws a random start on each read. Freeze the validation draws.
    val_batches = [tuple(t.cuda() for t in batch) for _ in range(3) for batch in val]
    model = ACTPolicy(cfg, argparse.Namespace(**cfg)).cuda()
    optimizer = model.configure_optimizers()
    root.mkdir(parents=True, exist_ok=False)
    with (root / "dataset_stats.pkl").open("xb") as f:
        pickle.dump(stats, f)
    (root / "deploy.yml").write_text(yaml.safe_dump(cfg, sort_keys=False))
    seeds = [r["seed"] for r in manifest["episodes"]]
    run = dict(**vars(args), train_seeds=seeds[:split], val_seeds=seeds[split:],
               held_out_seeds=[r["seed"] for r in manifest["held_out"]],
               gpu=torch.cuda.get_device_name(0), torch=str(torch.__version__),
               manifest_sha256=manifest_sha256, processed_dir=str(data_dir),
               parameters=sum(t.numel() for t in model.parameters()))
    save(root / "train.json", run)
    start = time.monotonic()
    step = 0
    with (root / "metrics.jsonl").open("x") as log:
        for epoch in range(args.epochs + 1):
            sums = {}
            if epoch:
                model.train()
                for batch in train:
                    rgb, qpos, target, pad = (t.cuda(non_blocking=True) for t in batch)
                    optimizer.zero_grad(set_to_none=True)
                    losses = model(qpos, rgb, target, pad)
                    if not torch.isfinite(losses["loss"]):
                        raise FloatingPointError("non-finite training loss")
                    losses["loss"].backward()
                    optimizer.step()
                    step += 1
                    for key, value in losses.items():
                        sums[key] = sums.get(key, 0.) + value.item() * len(qpos)
            row = dict(epoch=epoch, step=step, val_normalized_l1=validate(model, val_batches),
                       elapsed_s=round(time.monotonic()-start, 2),
                       **{"train_"+k: v/split for k,v in sums.items()})
            line = json.dumps(row, allow_nan=False)
            print(line, flush=True)
            print(line, file=log, flush=True)
    weights = root / "policy_last.ckpt"
    torch.save(model.state_dict(), weights)
    save(root / "complete.json", dict(epoch=epoch, steps=step, sha256=checksum(weights),
                                       stats_sha256=checksum(root / "dataset_stats.pkl")))
    print(f"Saved {weights.resolve()}", flush=True)


if __name__ == "__main__":
    main()
