"""Fit LingBot-VLA's Robotwin normalizer on the MILLI training split only."""
import argparse
import hashlib
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import h5py
import numpy as np

from milli_eval.common import load, require, sha


def _statistics(values):
    values = np.concatenate(values).astype(np.float64)
    q = np.quantile(values, [0.01, 0.02, 0.98, 0.99], axis=0)
    return dict(mean=values.mean(axis=0).tolist(), std=values.std(axis=0).tolist(),
                q01=q[0].tolist(), q02=q[1].tolist(), q98=q[2].tolist(), q99=q[3].tolist())


def prepare_lingbot(raw: Path, target: Path) -> Path:
    """Return an absolute norm_stats_file without replacing a different export."""
    raw = Path(raw).resolve(strict=True)
    target = Path(target).expanduser().absolute()
    manifest = raw / "manifest.json"
    encoded = manifest.read_bytes()
    data = json.loads(encoded)
    rows, held = data["episodes"], data["held_out"]
    require(data["config"] == "milli_dual6" and data.get("action_type", "joint") == "joint"
            and data["frequency"] == 10, "expected MILLI dual-arm 10 Hz joint data")
    require(len(rows) >= 5 and held, "expected training, validation and held-out data")
    for key in ("seed", "layout_id"):
        require(len({r[key] for r in rows + held}) == len(rows + held), f"overlapping {key}")

    # Match the MILLI ACT / DP split. Count every frame once, with absolute
    # commands at t, without chunk padding or dropping the final partial batch.
    train = rows[:len(rows) * 4 // 5]
    fields = {"state": "observation.state", "action": "action"}
    parts = {"arm": 6, "ee": 1}
    vectors = {}
    for i, row in enumerate(train):
        path = raw / "data" / f"episode_{i:07d}.hdf5"
        require(path == raw / row["file"] and row["task"] == data["task"] and row["frames"] > 0
                and sha(path) == row["sha256"], f"unexpected training episode: {path}")
        with h5py.File(path, "r") as h:
            require(h.attrs["sim"] and h["additional_info/frequency"][()] == 10
                    and h.attrs["action_alignment"] == "next_state"
                    and all(h.attrs[k] == row[k] for k in ("seed", "layout_id")),
                    f"episode metadata mismatch: {path}")
            for group, prefix in fields.items():
                for part, width in parts.items():
                    # Robotwin reconstructs [L arm, L grip, R arm, R grip] from
                    # two 12-wide arm and two 2-wide effector statistics arrays.
                    key = f"{prefix}.{'arm' if part == 'arm' else 'effector'}.position"
                    pair = [h[f"{group}/{side}_{part}_joint_states"][:] for side in ("left", "right")]
                    require(all(v.shape == (row["frames"], width) and np.isfinite(v).all() for v in pair),
                            f"invalid {key} in {path}")
                    vectors.setdefault(key, []).append(np.concatenate(pair, axis=1))

    require(manifest.read_bytes() == encoded, "manifest changed during normalization")
    result = dict(norm_stats={k: _statistics(v) for k, v in vectors.items()},
                  count=sum(r["frames"] for r in train),
                  provenance=dict(manifest_sha256=hashlib.sha256(encoded).hexdigest(),
                                  task=data["task"], config=data["config"], frequency=data["frequency"],
                                  episodes=len(train), train_seeds=[r["seed"] for r in train],
                                  episode_sha256=[r["sha256"] for r in train]))
    # Publish the completed file exclusively, including under concurrent launches.
    target.parent.mkdir(parents=True, exist_ok=True)
    if not target.exists():
        payload = json.dumps(result, indent=2, allow_nan=False) + "\n"
        with NamedTemporaryFile("w", encoding="utf-8", dir=target.parent) as tmp:
            tmp.write(payload)
            tmp.flush()
            try:
                os.link(tmp.name, target)
            except FileExistsError:
                pass
    require(not target.is_symlink() and target.is_file() and load(target) == result,
            f"existing LingBot statistics do not match this training split: {target}")
    return target.resolve(strict=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw", type=Path, required=True)
    parser.add_argument("--target", type=Path, required=True)
    print(prepare_lingbot(**vars(parser.parse_args())))
