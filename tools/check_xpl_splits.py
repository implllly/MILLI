"""Check managed data routing with real local exports, without loading policy weights."""
import argparse
from pathlib import Path
import subprocess
from milli_eval.common import load, require, save, sha
from xpl import parser, check_manifest
from xpl_runtime import Runtime, XPL, HOME
from xpl_catalog import catalog

def check(name, run_id, version):
    args = parser().parse_args(["train", "--ckpt_name", run_id, "--policy_name", name])
    rt = Runtime(args)
    require(rt.managed_version() == version, "wrong training dataset version")
    receipt = rt.validate_lerobot(version)
    rt.bind_dataset()
    split = load(rt.raw / "manifest.json")
    n = len(split["episodes"]) * 4 // 5
    require(receipt["seeds"] == [row["seed"] for row in split["episodes"][:n]], "validation data leak")
    result = dict(version=version, episodes=n, frames=receipt["frames"], manifest=receipt["manifest_sha256"])
    if name == "GR00T_N17":
        dst = Path(rt.env["GR00T_LEROBOT_HOME"]) / rt.tag
        result["relative_stats"] = sha(dst / "meta/relative_stats.json")
        result["modality"] = sha(dst / "meta/modality.json")
    if name == "Abot_M0":
        dst = Path(rt.env["ABOT_DATA_ROOT"]) / rt.env["ABOT_DATASET_REPO"]
        result["modality"] = sha(dst / "meta/modality.json")
    if name == "LingBot_VLA":
        result["stats"] = sha(Path(rt.env["LINGBOT_VLA_NORM_STATS_FILE"]))
    if name == "DreamZero":
        cmd = rt.training_argv("train", catalog(XPL)["policies"][name])
        # The reviewed script's dry run resolves data and prints torchrun without starting it.
        require(cmd[0:2] == ["bash", "train.sh"], "unexpected DreamZero profile")
        env = dict(rt.env, DREAMZERO_DRY_RUN="1", PYTHON=str(HOME/"lerobot3-env/.venv/bin/python"))
        out = subprocess.check_output(cmd, cwd=rt.policy, env=env, text=True)
        require("agibot_data_root=" + str(rt.lerobot3) in out and "native_dojo_action=true" in out
                and "data=dreamzero/robodojo_native_relative" in out and "action_dim=14" in out,
                "unexpected upstream training command")
        result["upstream_dry_run"] = True
    return result

if __name__ == "__main__":
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("--ckpt_name", required=True)
    arg.add_argument("--out", type=Path, required=True)
    opts = arg.parse_args()
    check_manifest(Runtime(parser().parse_args(["train", "--ckpt_name", opts.ckpt_name])))
    report = {}
    for ver, group in [("v2.1", ["RISE", "Being_H05", "AHA_WAM", "Abot_M0", "LingBot_VA",
                                 "LingBot_VLA", "GR00T_N17"]),
                       ("v3.0", ["DreamZero", "SmolVLA", "InternVLA_A1", "GalaxeaVLA"])]:
        for policy in group:
            report[policy] = check(policy, opts.ckpt_name, ver)
            print(policy, report[policy], flush=True)
    save(opts.out, dict(scope="training split selection and adapter metadata only", policies=report))
