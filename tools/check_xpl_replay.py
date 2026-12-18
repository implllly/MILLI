"""Replay exported AC-One ACT queries using the deployment interpreter, without a simulator."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import h5py
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
XPL = ROOT.parent / "XPolicyLab"
ACT = XPL / "policy/ACT"
sys.path[:0] = [str(p) for p in (ROOT.parent, XPL, ACT / "detr", ROOT, ROOT / "link")]

from milli_eval.common import load, require, sha
from runner import capture
from milli_xpl import Policy
from XPolicyLab.utils.checkpoint_resolver import resolve_checkpoint_root
from XPolicyLab.utils.process_data import decode_obs_images, get_action_dim


def load_policy(case):
    """Validate the evaluation's declared weights and load the same class as setup_policy_server."""
    name = case["checkpoint"]
    require(Path(name).name == name and name not in (".", ".."), "invalid checkpoint name")
    folder = resolve_checkpoint_root({"ckpt_name": name}, ACT / "checkpoints", policy_dir=ACT)
    cfg = yaml.safe_load((folder / "deploy.yml").read_bytes())
    complete = load(folder / "complete.json")
    require(sha(folder / "policy_last.ckpt") == case["checkpoint_sha256"] == complete["sha256"],
            "ACT checkpoint digest differs from the evaluation plan")
    require(sha(folder / "dataset_stats.pkl") == complete["stats_sha256"], "ACT normalization changed")
    require(cfg["policy_name"] == "ACT" and cfg["task_name"] == case["task"]
            and cfg["action_type"] == "joint" and cfg["env_cfg_type"] == "milli_dual6"
            and cfg["temporal_agg"] is True, "expected dual-arm ACT with temporal aggregation")
    cfg["ckpt_dir"] = str(folder)
    cfg["action_dim"] = get_action_dim(cfg["env_cfg_type"], cfg["action_type"])
    os.environ["ACT_ACTION_DIM"] = str(cfg["action_dim"])
    from XPolicyLab.policy.ACT.model import Model

    model = Model(cfg)
    model.reset()
    return model, dict(checkpoint=name, checkpoint_sha256=complete["sha256"],
                       stats_sha256=complete["stats_sha256"], deploy_sha256=sha(folder / "deploy.yml"),
                       camera_order=cfg["camera_names"], temporal_agg=cfg["temporal_agg"])


def replay(case, raw, limit):
    # check_file independently binds the HDF5 actions to episode.npz and result.json.
    audit = capture.check_file(raw)
    result = load(raw / "result.json")
    record = result["recording"]
    require(sha(raw / "states.h5") == record["states"]["sha256"], "input receipt archive mismatch")
    require(result["seed"] == case["seed"] and result["method"] == "milli_xpl:make"
            and result["privileged"] is False, "unexpected rollout identity")
    n = audit["steps"] if limit is None else limit
    require(0 < n <= audit["steps"], "invalid replay length")
    with (h5py.File(raw / "observations.h5", "r") as f,
          h5py.File(raw / "states.h5", "r") as states):
        port = SimpleNamespace(**json.loads(f["meta/interface"][()]))
        require(port.profile == "rgb_proprio" and port.action == "joint"
                and port.control_hand == "both" and port.task == "life/" + case["task"],
                "unexpected ACT interface")
        bridge = Policy(port)
        requests = json.loads(states["requests"][()])
        events = json.loads(f["meta/events"][()])
        require(len(requests) == len(events) == audit["steps"]
                and np.array_equal(f["data/query_tick"][:], np.arange(len(events))),
                "expected one ACT inference per control step")
        model, report = load_policy(case)
        predictions = []
        for i in range(n):
            # Public, lossless HDF5 observations only. No review MP4, geometry or rewards.
            obs = capture.packet(f, i)
            event, call = events[i], requests[i]
            require(event["tick"] == call["tick"] == i and event["planned"] == 1
                    and capture._fingerprint(obs) == event["hash"], f"observation mismatch at tick {i}")
            delivery, = call["deliveries"]
            require(delivery["role"] == "policy" and set(delivery["cameras"]) == set(bridge.cameras),
                    f"camera set mismatch at tick {i}")
            for camera in bridge.cameras:
                digest = hashlib.sha256(obs["images"][camera].tobytes()).hexdigest()
                require(digest == delivery["rgb_sha256"][camera], f"changed {camera} at tick {i}")
            # Reset only once. ACT's temporal ensemble depends on every preceding image.
            model.update_obs(decode_obs_images(bridge.observation(obs)))
            action, = bridge.actions(model.get_action())
            predictions.append(action)
        observed = f["data/actions"][:n]
    predicted = np.stack(predictions)
    require(predicted.shape == observed.shape == (n, 14), "unexpected action matrix")
    # No RGB compression loss. Permit small GPU floating-point variation, using
    # absolute tolerances for joint radians and gripper opening in metres.
    error = np.abs(predicted - observed).reshape(n, 2, 7)
    tolerances = np.array([2e-6] * 6 + [2e-7])
    bad = np.flatnonzero((error > tolerances).any(axis=(1, 2)))
    report.update(seed=result["seed"], episode=case["episode_id"], steps_total=audit["steps"],
                  steps_replayed=n, matched_steps=n-len(bad), exact=np.array_equal(predicted, observed),
                  verified=not len(bad), first_mismatch=int(bad[0]) if len(bad) else None,
                  max_joint_error_rad=float(error[:, :, :6].max()),
                  max_gripper_error_m=float(error[:, :, 6].max()),
                  atol_joint_rad=float(tolerances[0]), atol_gripper_m=float(tolerances[6]),
                  observations_sha256=record["sha256"], episode_sha256=result["archive"],
                  states_sha256=record["states"]["sha256"])
    for key, matrix in (("recorded", observed), ("replayed", predicted)):
        report[key + "_actions_f64le_sha256"] = hashlib.sha256(matrix.astype("<f8").tobytes()).hexdigest()
        report[key + "_first_action"] = matrix[0].tolist()
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evaluation", type=Path, help="MILLI evaluation export containing records/plan.json")
    parser.add_argument("--case", type=int, default=0, help="zero-based episode index")
    parser.add_argument("--steps", type=int, help="replay this many steps starting from reset (default all)")
    parser.add_argument("--out", type=Path, help="new JSON report outside the evaluation export")
    args = parser.parse_args()
    folder = args.evaluation.resolve()
    case = load(folder / "records/plan.json")["cases"][args.case]
    raw = (folder / case["raw"]).resolve()
    require(raw.is_relative_to(folder / "records/raw"), "invalid raw episode path")
    report = replay(case, raw, args.steps)
    payload = json.dumps(report, indent=2, allow_nan=False)
    print(payload)
    if args.out:
        require(not args.out.resolve().is_relative_to(folder), "keep the evaluation export unchanged")
        with args.out.open("x") as out:
            out.write(payload + "\n")
    if not report["verified"]:
        raise SystemExit("ACT predictions differ from the captured actions")


if __name__ == "__main__":
    main()
