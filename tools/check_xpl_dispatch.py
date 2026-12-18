"""Verify adapter selection and the real XPolicyLab configuration parser without loading weights."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from xpl import parser
from milli_eval.common import require, save
from xpl_catalog import REVIEWED, catalog
from xpl_compat import GROUPS
from xpl_client import agent, parse_args as client_args, plan
from xpl_runtime import Runtime, XPL
from XPolicyLab.setup_policy_server import parse_args_and_config


def check_config(name, action):
    opts = parser().parse_args(["eval", "--dry-run", "--policy_name", name, "--ckpt_name", "dispatch_check",
                                "--action_type", action])
    rt = Runtime(opts)
    root, deploy, cfg = rt.deployment()
    cmd = rt.server_argv(19000, root, deploy, cfg)
    require(cmd[2] == str(XPL / "setup_policy_server.py"), "test requires the upstream server")
    with patch.object(sys, "argv", cmd[2:]):
        actual = parse_args_and_config()
    require(actual["policy_name"] == name and actual["bench_name"] == "MILLI" and actual["action_dim"] == rt.dim
            and actual["env_cfg_type"] == "milli_dual6" and actual["action_type"] == action
            and actual["action_dim"] == {"joint": 14, "ee": 16}[action]
            and actual["port"] == 19000 and actual["host"] == "127.0.0.1"
            and actual["eval_batch"] is opts.eval_batch and actual["ckpt_name"] == opts.ckpt_name,
            "upstream deployment override mismatch")
    launch = plan(opts)
    require(launch["defaults"]["agent"] == agent(opts) and launch["cases"] == [{"seed": 0}],
            "invalid MILLI evaluation launch")
    # Emulate the common run_sim_env_client.sh handoff without starting a shell or a policy.
    argv = ["eval_policy.sh", "--bench_name", "MILLI", "--task_name", opts.task_name, "--policy_name", name,
            "--env_cfg_type", opts.env_cfg_type, "--protocol", opts.protocol, "--eval_batch", str(opts.eval_batch),
            "--additional_info", f"ckpt_name={opts.ckpt_name},action_type={action}"]
    with patch.object(sys, "argv", argv), patch.dict(os.environ, {}, clear=True):
        client = client_args()
    require(client.ckpt_name == opts.ckpt_name and client.action_type == action
            and client.eval_batch is opts.eval_batch and client.protocol == opts.protocol,
            "common client argument mismatch")
    require(plan(client)["defaults"]["action"] == launch["defaults"]["action"]
            == {"joint": "joint", "ee": "pose_base"}[action], "client action mapping mismatch")
    return opts, rt


def check(name, row):
    opts, rt = check_config(name, "joint")
    check_config(name, "ee")
    require(row["server"], "no model entry")
    audit = row["eval_sh"]
    for ref in audit.get("evidence", ()):
        lines = (rt.policy / ref["file"]).read_text().splitlines()
        require(0 < ref["line"] <= len(lines) and lines[ref["line"] - 1].strip(),
                f"invalid source reference {ref['file']}:{ref['line']}")
    if row["training_entry"] in ("eval_only", "native"):
        require(row["train"] == "missing" and not row["can_pass_standard_args"]["train"],
                "unexpected top-level training entry")
    files = ["eval.sh", "setup_eval_policy_server.sh", "setup_eval_env_client.sh"]
    for script in files:
        subprocess.run(["bash", "-n", rt.policy/script], check=True, capture_output=True)
    result = dict(launch_config_checked=True, protocol=opts.protocol, batch=opts.eval_batch, client=agent(opts),
                  eval_sh=audit, training_entry=row["training_entry"], config_actions_checked=["joint", "ee"])
    for stage, key in [("prepare", "process_data"), ("train", "train")]:
        try:
            command = rt.training_argv(stage, row)
        except ValueError:
            command = None
        require(bool(command) == row["can_pass_standard_args"][key],
                f"{stage} capability mismatch")
        if command:
            require(any("MILLI" in x for x in command) and any("dispatch_check" in x for x in command),
                    f"wrong dataset in {stage}")
        result[stage + "_argv_checked"] = bool(command)
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    report = catalog(XPL)
    rows, errors = {}, {}
    if report["revision"] == REVIEWED:
        names = [name for group in GROUPS.values() for name in group]
        require(len(names) == len(set(names)) and set(names) == set(report["policies"]),
                "direct-launch review must cover each policy exactly once")
    for name, row in report["policies"].items():
        try:
            if report["revision"] == REVIEWED:
                require(row["eval_sh"]["status"] != "unknown", "missing, modified or unreviewed evaluation entry")
            rows[name] = check(name, row)
        except (Exception, SystemExit) as error:
            errors[name] = str(error).replace(str(XPL.parent), "<workspace>").replace(str(Path.home()), "~")
    stats = {key: sum(bool(v.get(key)) for k, v in rows.items() if k != "demo_policy")
             for key in ["launch_config_checked", "prepare_argv_checked", "train_argv_checked", "batch"]}
    stats.update(errors=len(errors), models=len(report["policies"]) - int("demo_policy" in report["policies"]))
    stats["compatibility"] = report["counts"]["compatibility"]
    if args.out:
        save(args.out, dict(scope="Static launcher audit and parser checks only. No model or training was run.",
                            revision=report["revision"], counts=stats, policies=rows, errors=errors))
    print(json.dumps({"counts": stats, "errors": errors}, indent=2, ensure_ascii=False))
    if errors or not rows:
        sys.exit(1)


if __name__ == "__main__":
    main()
