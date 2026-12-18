"""MILLI client for an already running XPolicyLab server. No model code is imported."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import uuid

from milli_eval.common import ROOT, load, require, save, sha, token
from xpl_tasks import add_task_args, agent, suite
from xpl_result import publish

# The official metadata helpers resolve env_cfg relative to the source checkout.
HOME = ROOT.parent
sys.path.insert(0, str(HOME))
from XPolicyLab.utils.process_data import get_batch_size, get_robot_action_dim_info


def boolean(value):
    if isinstance(value, bool):
        return value
    if value.lower() in ("true", "1", "yes"):
        return True
    if value.lower() in ("false", "0", "no"):
        return False
    raise argparse.ArgumentTypeError("expected true or false")


def plan(args, manifest=None):
    """Keep the original single-task API while accepting native suites."""
    return suite(args, manifest)


def run_client(args, spec, out, env):
    """Use one environment per episode and one shared evaluation ID for all connections."""
    cfg = token(args.env_cfg_type)
    dims = get_robot_action_dim_info(cfg)
    batch = boolean(getattr(args, "eval_batch", None) or False)
    if batch:
        require(get_batch_size(cfg) == 1, "MILLI batch RPC requires scene.num_envs=1")
    child = dict(env, MILLI_XPL_DIMS=json.dumps(dims), MILLI_XPL_ACTION_TYPE=args.action_type,
                 MILLI_XPL_BATCH="1" if batch else "0",
                 MILLI_XPL_PROTOCOL=getattr(args, "protocol", None) or "ws")
    if agent(args) == "milli_xpl_deploy:make":
        policy = token(args.policy_name)
        deploy = HOME / "XPolicyLab" / "policy" / policy / "deploy.py"
        require(deploy.is_file(), f"missing XPolicyLab deployment loop {deploy}")
        child["MILLI_XPL_DEPLOY_POLICY"] = policy
    child.setdefault("MILLI_XPL_EVALUATION_ID", uuid.uuid4().hex)
    require(child.get("MILLI_XPL_URL"), "missing XPolicyLab service URL")
    evaluation = Path(out).resolve() / "eval"
    proc = subprocess.run(["bash", ROOT / "milli", "eval", "--plan", Path(spec).resolve(),
                           "--out", evaluation, "--agent", agent(args), "--video-renderer", "mujoco",
                           "--video-width", "320", "--video-fps", "10"], env=child)
    # MILLI returns 2 for a completed sweep with incomplete evidence. Publish
    # missing/invalid outcomes before returning the failure to the caller.
    if proc.returncode and not (evaluation / "records/manifest.json").is_file():
        proc.check_returncode()
    result = publish(evaluation.parent)
    print(f"[MILLI] {result['scored']}/{result['planned']} scored, {result['passed']} passed. "
          f"Summary: {evaluation.parent / 'summary.json'}", flush=True)
    proc.check_returncode()
    require(result["verification"]["complete"], "incomplete evaluation bundle")
    return evaluation


def _checkpoint(args):
    """Return the display basename and an optional local dataset ID, without probing checkpoints."""
    name = args.ckpt_name
    if not name:
        return None, None
    base = name.replace("\\", "/").rstrip("/").rsplit("/", 1)[-1]
    require(base not in ("", ".", "..") and base.isprintable(), "invalid checkpoint basename")
    if base != name:
        return base, None
    prefix = args.bench_name + "-"
    suffix = f"-{args.env_cfg_type}-{args.action_type}-{args.seed}"
    if name.startswith(prefix) and name.endswith(suffix):
        name = name[len(prefix):-len(suffix)]
    try:
        return base, token(name)
    except ValueError:
        return base, None


def manifest_for(args):
    if args.manifest is not None:
        return args.manifest
    if args.dataset_name:
        path = HOME / "data" / args.bench_name / args.dataset_name / args.env_cfg_type / "manifest.json"
        if path.is_file():
            return path
    return None


def parse_args():
    launcher = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    # The official launcher supplies checkpoint and action type in additional_info.
    launcher.add_argument("--additional_info", default="")
    extra, _ = launcher.parse_known_args()
    p = argparse.ArgumentParser(description=__doc__, parents=[launcher], allow_abbrev=False)
    fields = {}
    for item in extra.additional_info.split(","):
        key, sep, value = item.partition("=")
        if sep:
            fields[key.strip()] = value.strip()

    def setting(name, default=None):
        return fields.get(name, os.environ.get("MILLI_XPL_" + name.upper(), default))

    p.add_argument("--bench_name", default="MILLI", choices=["MILLI"])
    p.add_argument("--root_dir", type=Path, default=HOME)
    p.add_argument("--policy_name", type=token, required=True)
    p.add_argument("--task_name", default="lens")
    add_task_args(p)
    p.set_defaults(tasks=setting("tasks"), seeds=setting("seeds"), domain=setting("domain"))
    p.add_argument("--env_cfg_type", type=token, default="milli_dual6")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=19000)
    p.add_argument("--protocol", choices=("ws", "legacy_tcp"), default="ws")
    p.add_argument("--eval_batch", type=boolean, nargs="?", const=True, default=False)
    p.add_argument("--device_id", default="0", help="launcher device label, CPU simulator")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--ckpt_name", default=setting("ckpt_name"))
    p.add_argument("--action_type", choices=("joint", "ee"), default=setting("action_type", "joint"))
    p.add_argument("--stream", type=boolean, nargs="?", const=True, default=setting("stream", True),
                   help="send intermediate observations as in XPolicyLab deploy.py (default true)")
    p.add_argument("--deploy_loop", action=argparse.BooleanOptionalAction, default=None,
                   help="run the installed policy's trusted deploy.py instead of generic RPCs")
    p.add_argument("--arm", default=setting("arm"))
    p.add_argument("--hand", choices=("auto", "left", "right"), default=setting("hand", "auto"))
    p.add_argument("--language", choices=("en", "zh"), default=setting("language", "en"))
    p.add_argument("--observation", choices=("proprio", "rgb", "rgb_proprio"),
                   default=setting("observation", "rgb_proprio"))
    for name, default in (("episodes", 1), ("frames", None), ("width", 640), ("samples", 1),
                          ("threads", 8), ("hz", None), ("chunk", 12), ("stride", 1)):
        p.add_argument("--" + name, type=int, default=setting(name, default))
    for name in ("plan", "out", "manifest"):
        p.add_argument("--" + name, type=Path, default=setting(name))
    args = p.parse_args()
    if args.deploy_loop is None and setting("deploy_loop") is not None:
        args.deploy_loop = boolean(setting("deploy_loop"))
    require(args.root_dir.resolve() == HOME, f"expected workspace root {HOME}")
    require(0 < args.port < 65536, "invalid server port")
    require(args.action_type in ("joint", "ee"), "action_type must be joint or ee")
    require(not (args.plan and (args.manifest or args.tasks or args.seeds or args.domain)),
            "a custom plan already defines its tasks and episodes")
    args.ckpt_name, args.dataset_name = _checkpoint(args)
    return args


def main():
    args = parse_args()
    host = args.host
    if ":" in host and not host.startswith("["):
        host = "[" + host + "]"
    env = dict(os.environ, MILLI_XPL_URL=f"ws://{host}:{args.port}")
    provenance = dict(policy=args.policy_name, declared_checkpoint=args.ckpt_name,
                      checkpoint_verified=False, env_cfg_type=args.env_cfg_type, action=args.action_type,
                      protocol=args.protocol, batch=args.eval_batch, agent=agent(args), seed=args.seed,
                      device_id=args.device_id)
    if args.plan:
        provenance["split"] = "custom plan, no held-out claim"
        from milli_eval.cli import read_plan
        spec = read_plan(args.plan)
        # No local weight has been authenticated for an external service.
        spec.pop("checkpoint_sha256", None)
        spec.pop("checkpoint", None)
    else:
        manifest = manifest_for(args)
        if manifest:
            provenance.update(manifest_sha256=sha(manifest), manifest=str(manifest.resolve()))
            env.setdefault("MILLI_VISUAL_PROFILE", "realistic")
        provenance["split"] = "held_out" if manifest else "seeded"
        spec = plan(args, load(manifest) if manifest else None)
    out = args.out.resolve() if args.out else ROOT / "runs" / ("xpl-" + uuid.uuid4().hex[:12])
    out.mkdir(parents=True, exist_ok=False)
    save(out / "provenance.json", provenance)
    if "plan_sha256" in spec:
        # Preserve the native scorecard directory and its verified rules/seed table.
        path = args.plan
    else:
        path = out / "plan.json"
        save(path, spec)
    print(f"[MILLI] Evaluating {args.policy_name} in {out}", flush=True)
    result = run_client(args, path, out, env)
    print(f"[MILLI] Verified {result / 'report.html'}")


if __name__ == "__main__":
    main()
