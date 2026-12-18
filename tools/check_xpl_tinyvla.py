"""Read-only QA for XPolicyLab TinyVLA data converted from MILLI dual AC-One episodes."""
import argparse
import hashlib
import json
from pathlib import Path

import h5py
import numpy as np
from XPolicyLab.utils.process_data import decode_image_bit

from check_xpl_data import CAMERAS, FIELDS, require


def check_episode(src, dst, row, source_name):
    n = row["frames"]
    require(n > 0 and src.attrs["seed"] == row["seed"]
            and src.attrs["layout_id"] == row["layout_id"], "source metadata mismatch")
    require(src.attrs["sim"] and dst.attrs["sim"] and not dst.attrs["compress"],
            "wrong simulation or JPEG flags")
    require(src["additional_info/frequency"][()] == 10, "unexpected sampling rate")
    require(Path(dst.attrs["xpolicylab_source"]).resolve(strict=True) == Path(src.filename),
            "wrong XPolicyLab source episode")
    require(dst.attrs["xpolicylab_task_name"] == source_name, "wrong XPolicyLab task directory")
    instruction = src["instruction"].asstr()[()]
    require(instruction.strip() and dst["language_raw"].asstr()[:].tolist() == [instruction]
            and json.loads(dst["instructions"].asstr()[()]) == [instruction], "instruction mismatch")

    for group, key in (("state", "observations/qpos"), ("action", "action")):
        require(set(src[group]) == set(FIELDS), f"wrong {group} fields")
        actual = dst[key][:]
        require(actual.shape == (n, 14) and actual.dtype == np.float32
                and np.isfinite(actual).all(), f"invalid {key}")
        for field, columns in FIELDS.items():
            np.testing.assert_array_equal(actual[:, columns], src[group][field][:].astype(np.float32),
                                          err_msg=f"{group}/{field}")
    qvel = dst["observations/qvel"]
    require(qvel.shape == (n, 14) and qvel.dtype == np.float32 and not qvel[:].any(), "wrong qvel")

    require(set(src["vision"]) == set(dst["observations/images"]) == CAMERAS, "wrong cameras")
    require((dst.attrs["image_height"], dst.attrs["image_width"]) == (480, 640), "wrong dimensions")
    samples = sorted({0, n // 2, n - 1})
    for camera in CAMERAS:
        colors = src[f"vision/{camera}/colors"]
        rgb = dst[f"observations/images/{camera}"]
        require(len(colors) == n and rgb.shape == (n, 480, 640, 3) and rgb.dtype == np.uint8,
                f"invalid image stream {camera}")
        for i in samples:
            np.testing.assert_array_equal(rgb[i], decode_image_bit(colors[i]), err_msg=f"{camera}[{i}]")
    return len(CAMERAS) * len(samples)


def verify(raw, processed):
    raw, processed = raw.resolve(strict=True), processed.resolve(strict=True)
    path = raw / "manifest.json"
    encoded = path.read_bytes()
    manifest = json.loads(encoded)
    episodes = manifest["episodes"]
    require(episodes and manifest["config"] == raw.name == "milli_dual6"
            and manifest["frequency"] == 10, "expected dual-arm 10 Hz MILLI data")
    all_rows = episodes + manifest["held_out"]
    for key in ("seed", "layout_id"):
        require(len({row[key] for row in all_rows}) == len(all_rows), f"repeated {key}")
    names = [f"episode_{i:07d}.hdf5" for i in range(len(episodes))]
    for folder in (raw / "data", processed):
        require(sorted(f.name for f in folder.glob("*.hdf5")) == names, f"wrong episode set in {folder}")

    frames = compared = 0
    for name, row in zip(names, episodes):
        src_path = raw / "data" / name
        try:
            require(row["file"] == f"data/{name}" and row["task"] == manifest["task"],
                    "manifest order or task mismatch")
            require(hashlib.sha256(src_path.read_bytes()).hexdigest() == row["sha256"], "raw file changed")
            with h5py.File(src_path, "r") as src, h5py.File(processed / name, "r") as dst:
                compared += check_episode(src, dst, row, raw.parent.name)
            frames += row["frames"]
        except Exception as exc:
            raise ValueError(f"{name}, seed {row['seed']}: {exc}") from exc
    require(path.read_bytes() == encoded, "manifest changed during verification")
    return dict(verified=True, task=manifest["task"], source_task_dir=raw.parent.name,
                manifest_sha256=hashlib.sha256(encoded).hexdigest(), processed_dir=str(processed),
                episodes=len(episodes), held_out=len(manifest["held_out"]), frames=frames,
                source_paths_compared=len(episodes), instructions_compared=len(episodes),
                state_values_compared=frames*14, action_values_compared=frames*14,
                frequency=10, state_dim=14, action_dim=14, camera_frames=frames*len(CAMERAS),
                rgb_frames_compared=compared, rgb_sampling="first, middle and last per camera and episode")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw", type=Path, required=True)
    parser.add_argument("--processed", type=Path, required=True)
    print(json.dumps(verify(**vars(parser.parse_args())), indent=2))
