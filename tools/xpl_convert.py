"""Export accepted AC-One Everyday and industrial M3 demonstrations as XPolicyLab trajectories.

Use the MILLI interpreter with XPolicyLab and env_cfg beside the MILLI checkout.
For dual6 use the Everyday root and task name. For single6 use the benchmark root
and m3-insert, m3-drive or m3-cycle. No held-out images or states are read.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import av
import h5py
import numpy as np

# The wheel cannot locate the workspace's env_cfg relative to site-packages.
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from XPolicyLab.utils.process_data import (
    decode_image_bit, encode_image_bit, get_robot_action_dim_info, unpack_robot_state,
)

from milli_eval.common import load, require, sha
from xpl_actions import M3, M3_CATALOG, VIEWS, canonical_task, controller_targets, m3_items, m3_trajectory

UNITS = "left q1..q6 (rad), left finger gap (m), right q1..q6 (rad), right finger gap (m)"
ALIGNMENT = "10 Hz sample i: RGB[3*i], native_state[5*i], absolute native_action[min(5*i+4, N-1)]"
CONFIG = "milli_dual6"


def source_items(source, task, config):
    single = config == "milli_single6"
    require(single == (task in M3),
            "select milli_single6 for M3 04/05/08 and milli_dual6 for Everyday")
    catalog = (source / (M3_CATALOG if single else "manifest.json")).read_bytes()
    if single:
        items, rows = m3_items(source, task, catalog)
    else:
        groups = json.loads(catalog)
        require(task in groups, f"missing Everyday task: {task}")
        group = groups[task]
        items = group["items"]
        require(len(items) == group["accepted"], "incomplete Everyday manifest")
        rows = [None] * len(items)
    require(all(row["task"] == task and type(row["seed"]) is int for row in items)
            and all(len({x[k] for x in items}) == len(items) for k in ("seed", "layout_id")),
            "invalid or duplicate task, seed or layout")
    return hashlib.sha256(catalog).hexdigest(), items, rows


def trajectory(raw, item):
    require(sha(raw / "quality.json") == item["quality_sha256"], "quality digest")
    quality = json.loads((raw / "quality.json").read_bytes())
    require(all(quality[k] == item[k] for k in ("task", "seed", "layout_id"))
            and all(quality[k] is True for k in ("strict", "accepted", "physics_audit")),
            "ineligible demonstration")
    views = quality["videos"]
    require(set(views) == set(VIEWS), "camera inventory")
    for name in ("result.json", "interface.json", "frames30.npz", "calibration.json",
                 *(v + ".mp4" for v in VIEWS)):
        require(sha(raw / name) == quality["sha256"][name], f"digest mismatch: {name}")
    port = json.loads((raw / "interface.json").read_bytes())
    cal = json.loads((raw / "calibration.json").read_bytes())
    result = json.loads((raw / "result.json").read_bytes())
    require(port["arm"] == "ac" and port["control_hand"] == "both" and port["hz"] == 50
            and port["task"] == "life/" + item["task"] and port["action"] == "joint"
            and cal["seed"] == result["seed"] == item["seed"] and result["strict"] is True
            and cal["state"] == UNITS and tuple(cal["camera_order"]) == VIEWS, "AC-One contract")
    n = result["steps"]
    m = item["n_frames"]
    require(n > 0 and m == (n * 3 + 4) // 5, "duration mismatch")
    with np.load(raw / "frames30.npz", allow_pickle=False) as f:
        ticks = np.rint(np.arange(m) * 2000 / 30).astype(np.int64)
        for key, expected in (("time", np.arange(m) / 30), ("physical_tick", ticks),
                              ("exposure_s", ticks / 2000), ("action50_index", ticks // 40),
                              ("native_time", np.arange(n + 1) / 50)):
            require(np.array_equal(f[key], expected), f"incorrect clock: {key}")
        observed, native, actions = f["state"], f["native_state"], f["native_action"]
    require(observed.shape == (m, 14) and native.shape == (n + 1, 14) and actions.shape == (n, 14)
            and np.isfinite(native).all() and np.isfinite(observed).all()
            and np.isfinite(actions).all() and (actions >= port["low"]).all()
            and (actions <= port["high"]).all(), "invalid state or out-of-bounds command")
    # State N is terminal. It has no subsequent target and is never a training input.
    starts = np.arange(0, n, 5)
    state = observed[::3]
    require(np.array_equal(ticks[::3], starts * 40) and np.array_equal(state, native[starts]),
            "state at exposure differs from the 50 Hz observation")
    action = actions[np.minimum(starts + 4, n - 1)]
    return result["instruction"], views, state, action


def read_episode(source, item, action_type, row):
    if row is not None:
        raw, instruction, views, state, action, layout = m3_trajectory(source, item, row)
        state, action = controller_targets(item, state, action, action_type, layout=layout)
    else:
        raw = source / item["task"] / "raw" / str(item["seed"])
        instruction, views, state, action = trajectory(raw, item)
        if action_type == "ee":
            cal = load(raw / "calibration.json")
            require(cal["tcp"] == "world xyz (m), quaternion xyzw per arm", "unknown TCP convention")
            with np.load(raw / "frames30.npz", allow_pickle=False) as f:
                tcp = f["tcp"][::3]
            require(tcp.shape == (len(state), 14), "incorrect Everyday TCP shape")
            state, action = controller_targets(item, state, action, action_type, tcp=tcp,
                                               model_sha=cal["model_sha"])
    return raw, instruction, views, state, action


def write_camera(root, raw, view, info, count, frames):
    require(info["n_frames"] == count and info["fps"] == 30
            and (info["height"], info["width"]) == (480, 640), f"video metadata: {view}")
    camera = root.create_group("vision/cam_" + view)
    camera["shape"] = [480, 640, 3]
    colors = camera.create_dataset("colors", (frames,), dtype=h5py.vlen_dtype(np.uint8))
    seen = 0
    with av.open(str(raw / (view + ".mp4"))) as video:
        stream = video.streams.video[0]
        stream.thread_count = 1
        for i, frame in enumerate(video.decode(stream)):
            require(i < count and not frame.is_corrupt and frame.pts is not None
                    and abs(float(frame.pts * frame.time_base) - i / 30) < 1e-5
                    and (frame.height, frame.width) == (480, 640), f"{view} frame {i}")
            if i % 3 == 0 and i // 3 < frames:
                rgb = frame.to_ndarray(format="rgb24")
                colors[i // 3] = np.frombuffer(encode_image_bit(rgb, quality=95), dtype=np.uint8)
            seen += 1
    require(seen == count, f"truncated {view} stream")


def convert(source, item, row, target, dims, manifest):
    action_type = manifest.get("action_type", "joint")
    raw, instruction, views, state, action = read_episode(source, item, action_type, row)
    frames = len(action)
    fields = {k: unpack_robot_state(v, action_type, dims, source_type="dataset")
              for k, v in (("state", state), ("action", action))}
    attrs = dict(sim=True, action_alignment="next_state", sampling=manifest["sampling"],
                 units=manifest["units"],
                 seed=item["seed"], layout_id=item["layout_id"], quality_sha256=item["quality_sha256"])
    for key in ("control_hand", "action_type", "tcp_frame"):
        if key in manifest:
            attrs[key] = manifest[key]
    # An interrupted conversion can only leave a partial file. Completed episodes
    # are verified before reuse to guard against a changed split or source.
    path = target if target.exists() else target.with_suffix(".partial")
    if path != target:
        with h5py.File(path, "w") as root:
            root.attrs.update(attrs)
            root["data_format_version"] = "v1.0"
            root["instruction"] = instruction
            root["additional_info/frequency"] = 10
            for group, values in fields.items():
                for key, value in values.items():
                    root[group + "/" + key] = value
            for v in VIEWS:
                write_camera(root, raw, v, views[v], item["n_frames"], frames)
            if row is not None:
                # The active wrist and the physical right mount are the same camera.
                root["vision/cam_wrist"] = root["vision/cam_right_wrist"]
    with h5py.File(path, "r") as root:
        if row is not None:
            require(root["vision/cam_wrist"] == root["vision/cam_right_wrist"], "wrist alias")
        require(all(root.attrs[k] == value for k, value in attrs.items())
                and root["instruction"].asstr()[()] == instruction
                and root["additional_info/frequency"][()] == 10, f"metadata mismatch: {path}")
        for group, values in fields.items():
            require(set(root[group]) == set(values), f"incorrect {group} fields")
            for key, value in values.items():
                require(np.array_equal(root[group + "/" + key][:], value), f"invalid {group}/{key}")
        for v in VIEWS:
            colors = root["vision/cam_" + v + "/colors"]
            require(colors.shape == (frames,), "image count mismatch")
            for i in (0, frames // 2, frames - 1):
                bits = colors[i]
                rgb = decode_image_bit(bits)
                require(b"XPL-RGB1" in bits.tobytes() and rgb.shape == (480, 640, 3)
                        and rgb.dtype == np.uint8, f"JPEG round trip: {v} frame {i}")
    if path != target:
        path.replace(target)
    return dict(item, frames=frames, file="data/" + target.name, sha256=sha(target))


def export(source, task, count, out, env_cfg_type=CONFIG, action_type="joint", hand="auto"):
    source, out = source.resolve(), out.resolve()
    task = canonical_task(task)
    require(env_cfg_type in (CONFIG, "milli_single6") and action_type in ("joint", "ee"),
            "expected AC-One single6/dual6 demonstrations and joint or ee targets")
    single = env_cfg_type == "milli_single6"
    control = "right" if single else "both"
    require(hand in ("auto", control), f"{env_cfg_type} demonstrations require {control} control")
    digest, items, rows = source_items(source, task, env_cfg_type)
    require(0 < count < len(items), "need train and held-out episodes")
    dims = get_robot_action_dim_info(env_cfg_type)
    arms = 1 if single else 2
    require(dims["arm_dim"] == [6]*arms and dims["ee_dim"] == [1]*arms, "expected AC-One")
    sampling = ("10 Hz sample i: RGB[3*i], qpos_1khz[100*i], "
                "absolute actions_joint_1khz[min(100*i+99, N-1)]") if single else ALIGNMENT
    units = "right q1..q6 (rad), right finger gap (m)" if single else UNITS
    manifest = dict(task=task, source=str(source), config=env_cfg_type,
                    source_manifest_sha256=digest, frequency=10, units=units,
                    sampling=sampling, held_out=items[count:])
    # Keep legacy dual6-joint manifest bytes and HDF5 metadata stable.
    if single or action_type == "ee":
        manifest.update(action_type=action_type, control_hand=control)
    if single:
        manifest.update(source_manifest=M3_CATALOG, posture="ready")
    if action_type == "ee":
        order = "right" if single else "left then right"
        manifest.update(tcp_frame="base_link" if single else "world",
                        units=f"{order}: TCP xyz (m), quaternion wxyz, finger gap (m)",
                        sampling=sampling + "; FK of measured joints and absolute command separately")
    dest = out / "manifest.json"
    previous = load(dest) if dest.exists() else None
    if previous is not None:
        metadata = {k: v for k, v in previous.items() if k != "episodes"}
        require(metadata == manifest and len(previous["episodes"]) == count, "existing split differs")
    data = out / "data"
    data.mkdir(parents=True, exist_ok=True)
    files = [data / f"episode_{i:07d}.hdf5" for i in range(count)]
    require(set(data.glob("*.hdf5")) <= set(files), "unexpected extra episodes in output")
    episodes = []
    for i, target in enumerate(files):
        print(f"[{i+1}/{count}] {task} seed {items[i]['seed']}", flush=True)
        record = convert(source, items[i], rows[i], target, dims, manifest)
        if previous:
            require(previous["episodes"][i] == record, f"changed episode: {target}")
        episodes.append(record)
    manifest["episodes"] = episodes
    if previous is None:
        tmp = dest.with_suffix(".partial")
        tmp.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        tmp.replace(dest)
    print(f"{dest}: {len(episodes)} episodes, {sum(r['frames'] for r in episodes)} frames")
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--task", required=True)
    parser.add_argument("--count", type=int, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--env_cfg_type", choices=(CONFIG, "milli_single6"), default=CONFIG)
    parser.add_argument("--action_type", choices=("joint", "ee"), default="joint")
    parser.add_argument("--hand", choices=("auto", "right", "left", "both"), default="auto")
    export(**vars(parser.parse_args()))


if __name__ == "__main__":
    main()
