"""Verify a 10 Hz MILLI AC-One export and XPolicyLab's ACT conversion."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import h5py
import numpy as np
from XPolicyLab.utils.process_data import decode_image_bit


# Inspect storage independently of ACT's pack_robot_state.
FIELDS = {"left_arm_joint_states": slice(0, 6), "left_ee_joint_states": slice(6, 7),
          "right_arm_joint_states": slice(7, 13), "right_ee_joint_states": slice(13, 14)}
CAMERAS = {"cam_head", "cam_left_wrist", "cam_right_wrist"}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def dual_joint(src, frames):
    commands = src["native_action"]
    require(frames > 0 and frames == (len(commands)+4)//5,
            "unexpected 10 Hz frame count")
    ticks = np.arange(frames)
    images, steps = 3*ticks, 5*ticks
    np.testing.assert_allclose(src["exposure_s"][images], ticks/10, atol=1e-9, rtol=0)
    np.testing.assert_array_equal(src["action50_index"][images], steps)
    state = src["state"][images]
    np.testing.assert_array_equal(state, src["native_state"][steps])
    targets = commands[np.minimum(steps+4, len(commands)-1)]
    return state, targets


def schema(single, action_type):
    if not single and action_type == "joint":
        return FIELDS
    width = 7 if action_type == "joint" else 8
    fields = {}
    for i, prefix in enumerate(("",) if single else ("left_", "right_")):
        start = i*width
        end = start + width
        arm = "arm_joint_states" if action_type == "joint" else "ee_poses"
        fields[prefix + arm] = slice(start, end-1)
        fields[prefix + "ee_joint_states"] = slice(end-1, end)
    return fields


def check_episode(raw, act, frames, state, targets, single, action_type):
    fields = schema(single, action_type)
    dim = (7 if action_type == "joint" else 8) * (1 if single else 2)
    require(raw.attrs.get("action_type", "joint") == action_type, "incorrect action type")
    require(raw.attrs.get("sim") == 1 and act.attrs.get("sim") == 1, "expected simulation data")
    require(raw["additional_info/frequency"][()] == 10, "incorrect frequency")
    require(act.attrs.get("action_alignment") == "next_state", "incompatible ACT alignment")

    for group, dest, expected in (("state", "observations/qpos", state), ("action", "action", targets)):
        require(set(raw[group]) == set(fields), f"unexpected {group} fields")
        require(expected.shape == (frames, dim) and np.isfinite(expected).all(), f"invalid {group}")
        for key, cols in fields.items():
            field = raw[group][key]
            require(field.dtype in (np.float32, np.float64), f"incorrect dtype for {field.name}")
            np.testing.assert_array_equal(field[:], expected[:, cols].astype(field.dtype), err_msg=field.name)
        require(act[dest].dtype == np.float32, f"incorrect ACT dtype for {dest}")
        np.testing.assert_array_equal(act[dest][:], expected.astype(np.float32), err_msg=dest)

    keys = set(raw["vision"])
    if single:
        require(raw["vision/cam_wrist"] == raw["vision/cam_right_wrist"], "invalid wrist alias")
        keys.remove("cam_wrist")
    require(keys == set(act["observations/images"]) == CAMERAS, "wrong camera set")
    samples = sorted({0, frames//2, frames-1})
    for cam in CAMERAS:
        colors = raw[f"vision/{cam}/colors"]
        pixels = act[f"observations/images/{cam}"]
        require(len(colors) == frames, f"wrong source frame count for {cam}")
        require(pixels.shape == (frames, 480, 640, 3) and pixels.dtype == np.uint8,
                f"wrong ACT image shape or dtype for {cam}")
        for i in samples:
            rgb = decode_image_bit(colors[i])
            np.testing.assert_array_equal(pixels[i], cv2.resize(rgb, (640, 480)), err_msg=f"{cam}[{i}]")
    return len(CAMERAS)*len(samples)


def verify(raw, processed, source, task):
    # DP and TinyVLA import only the legacy schema and do not need MILLI's simulator.
    from xpl_actions import canonical_task
    from xpl_convert import read_episode, source_items

    processed = processed.resolve(strict=True)
    source = source.resolve(strict=True)
    task = canonical_task(task)
    manifest_path = raw / "manifest.json"
    encoded = manifest_path.read_bytes()
    manifest = json.loads(encoded)
    episodes, holdout = manifest["episodes"], manifest["held_out"]
    config, action_type = manifest["config"], manifest.get("action_type", "joint")
    single = config == "milli_single6"
    require(config in ("milli_single6", "milli_dual6") and action_type in ("joint", "ee"),
            "unknown AC-One action format")
    digest, original, rows = source_items(source, task, config)
    require(manifest["source_manifest_sha256"] == digest, "source catalog changed")
    require(manifest["task"] == task and manifest["frequency"] == 10, "invalid export metadata")
    dim = (7 if action_type == "joint" else 8) * (1 if single else 2)
    combined = episodes + holdout
    require(episodes and holdout and len(combined) == len(original), "incomplete manifest")
    for key in ("seed", "layout_id"):
        require(len({r[key] for r in combined}) == len(combined), f"repeated {key} in or across splits")
    require([(r["seed"], r["layout_id"]) for r in combined] ==
            [(r["seed"], r["layout_id"]) for r in original], "source manifest mismatch")
    for folder, pattern in ((raw/"data", "episode_{:07d}.hdf5"), (processed, "episode_{}.hdf5")):
        require({f.name for f in folder.glob("episode_*.hdf5")} ==
                {pattern.format(i) for i in range(len(episodes))}, f"unexpected episodes in {folder}")

    total = samples = 0
    for i, row in enumerate(episodes):
        seed, n = row["seed"], row["frames"]
        folder = source/task/"raw"/str(seed)
        try:
            if not single and action_type == "joint":
                with np.load(folder/"frames30.npz", allow_pickle=False) as src:
                    state, targets = dual_joint(src, n)
            else:
                _, _, _, state, targets = read_episode(source, original[i], action_type, rows[i])
            with (h5py.File(raw/"data"/f"episode_{i:07d}.hdf5") as xpl,
                  h5py.File(processed/f"episode_{i}.hdf5") as act):
                require(xpl.attrs["seed"] == seed and xpl.attrs["layout_id"] == row["layout_id"],
                        "XPolicyLab episode metadata mismatch")
                samples += check_episode(xpl, act, n, state, targets, single, action_type)
        except Exception as exc:
            raise ValueError(f"episode {i}, seed {seed}: {exc}") from exc
        total += n
    require(manifest_path.read_bytes() == encoded, "manifest changed during validation")
    return dict(verified=True, task=task, episodes=len(episodes), held_out=len(holdout),
                manifest_sha256=hashlib.sha256(encoded).hexdigest(), processed_dir=str(processed),
                seed_overlap=0, layout_overlap=0, frequency=10, frames=total,
                action_dim=dim, state_dim=dim, camera_frames=total*len(CAMERAS),
                rgb_frames_compared=samples, action_alignment="next_state")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("raw", "processed", "source"):
        parser.add_argument("--"+arg, type=Path, required=True)
    parser.add_argument("--task", required=True)
    print(json.dumps(verify(**vars(parser.parse_args())), indent=2))
