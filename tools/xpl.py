"""MILLI benchmark for XPolicyLab. Run bash milli xpl setup before first use. Use 'list' for adapters, 'inspect' for a specific policy."""
import argparse
import errno
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import uuid

from milli_eval.common import load, require, save, sha, token
from xpl_runtime import HOME, ROOT, XPL, Runtime
from xpl_client import plan, run_client, boolean
from xpl_catalog import catalog
from xpl_tasks import add_task_args, canonical_task, suite, task_listing
from xpl_result import summarize
from client_server.ws.model_client import WsModelClient


def show(record):
    print(json.dumps(record, ensure_ascii=False, indent=2, default=str), flush=True)


def port_number():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def wait_ready(args, server, port, client_env, log):
    deadline = time.monotonic() + args.startup_timeout
    while True:
        if server.poll() is not None:
            raise RuntimeError(f"model startup failed with exit {server.returncode}, see {log}")
        with socket.socket() as probe:
            try:
                probe.bind(("127.0.0.1", port))
            except OSError as exc:
                if exc.errno != errno.EADDRINUSE:
                    raise
                break
        if time.monotonic() >= deadline:
            raise TimeoutError(f"model startup timeout, see {log}")
        time.sleep(.5)
    if args.protocol == "ws":
        client = WsModelClient(url=client_env["MILLI_XPL_URL"],
                               evaluation_id=client_env["MILLI_XPL_EVALUATION_ID"],
                               trial_id=uuid.uuid4().hex, max_connect_seconds=10,
                               connect_retry_delay_s=.5, handshake_timeout_s=3)
        client.close()


def deploy(rt):
    args = rt.args
    checkpoint, path, cfg = rt.deployment()
    port = args.port or (19000 if args.stage == "serve" else 0 if args.dry_run else port_number())
    if args.dry_run:
        info = {}
    else:
        if "server" not in rt.profile:
            rt.check_python()
        info = rt.provenance(checkpoint, path, cfg)
    cmd = rt.server_argv(port, checkpoint, path, cfg)
    if args.stage == "serve":
        if args.dry_run:
            return show(dict(cwd=rt.policy, command=cmd))
        os.chdir(rt.policy)
        os.execvpe(cmd[0], cmd, rt.env)
    manifest = args.manifest or rt.raw / "manifest.json"
    if args.plan:
        info["split"] = "custom plan, no held-out claim"
        from milli_eval.cli import read_plan
        spec = read_plan(args.plan)
        spec.pop("checkpoint_sha256", None)
    else:
        if args.manifest:
            require(manifest.is_file(), f"missing manifest: {manifest}")
            if info.get("checkpoint_verified"):
                require(sha(manifest) == info["manifest_sha256"], "use the same held-out split as training")
        info["split"] = "held_out" if manifest.is_file() else "seeded"
        spec = plan(args, load(manifest) if manifest.is_file() else None)
    spec["checkpoint"] = checkpoint.name
    if info.get("checkpoint_verified"):
        spec["checkpoint_sha256"] = info["checkpoint_sha256"]
    if args.dry_run:
        return show(dict(cwd=rt.policy, command=cmd, plan=spec, batch=args.eval_batch, stream=args.stream))
    out = (args.out or ROOT / "runs" / f"xpl-{rt.name}-{uuid.uuid4().hex[:10]}").resolve()
    out.mkdir(parents=True, exist_ok=False)
    save(out / "provenance.json", info)
    plan_file = args.plan if "plan_sha256" in spec else out / "plan.json"
    if "plan_sha256" not in spec:
        save(plan_file, spec)
    client_env = dict(os.environ, MILLI_XPL_EVALUATION_ID=uuid.uuid4().hex,
                      MILLI_XPL_URL=f"ws://127.0.0.1:{port}")
    if manifest.is_file():
        client_env.setdefault("MILLI_VISUAL_PROFILE", "realistic")
    print(f"{rt.name}: {out}", flush=True)
    with (out / "server.log").open("x") as log:
        server = subprocess.Popen(cmd, cwd=rt.policy, env=rt.env, stdout=log, stderr=subprocess.STDOUT,
                                  start_new_session=True)
        try:
            wait_ready(args, server, port, client_env, log.name)
            print(f"XPolicyLab {rt.name} ready on {port}, batch={args.eval_batch}, stream={args.stream}", flush=True)
            run_client(args, plan_file, out, client_env)
        finally:
            import signal
            if server.poll() is None:
                try:
                    os.killpg(server.pid, signal.SIGTERM)
                    server.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid, signal.SIGKILL)
                    server.wait()
                except ProcessLookupError:
                    server.wait()


def check_manifest(rt):
    path = rt.raw / "manifest.json"
    if not path.exists():
        return None
    data = load(path)
    require(data["task"] == rt.args.task_name, "task mismatch for this dataset")
    require(data.get("config", rt.args.env_cfg_type) == rt.args.env_cfg_type, "robot mismatch")
    require(rt.args.action_type == data.get("action_type", "joint"), "action space differs from data")
    episodes = data["episodes"]
    held = data["held_out"]
    for field in ("seed", "layout_id"):
        require(len({row[field] for row in episodes + held}) == len(episodes) + len(held),
                f"duplicated {field} in manifest")
    for i, row in enumerate(episodes):
        f = rt.raw / "data" / f"episode_{i:07d}.hdf5"
        require(f.is_file() and sha(f) == row["sha256"], f"converted episode changed: {f}")
    require(len(list((rt.raw / "data").glob("*.hdf5"))) == len(episodes), "unexpected extra episodes")
    return data


def convert(rt):
    args = rt.args
    if not args.source:
        if not args.dry_run:
            check_manifest(rt)
        require(args.dry_run or (rt.raw / "manifest.json").is_file(),
                "use --source for MILLI demonstrations or 'prepare' to process existing XPolicyLab data")
        return
    cmd = [sys.executable, str(ROOT / "tools/xpl_convert.py"), "--source", str(args.source),
           "--task", args.task_name, "--count", str(args.count), "--out", str(rt.raw),
           "--env_cfg_type", args.env_cfg_type, "--action_type", args.action_type, "--hand", args.hand]
    if args.dry_run:
        show(dict(command=cmd))
    elif (rt.raw / "manifest.json").is_file():
        data = check_manifest(rt)
        require(len(data["episodes"]) == args.count and Path(data["source"]).resolve() == args.source.resolve()
                and data["source_manifest_sha256"] == sha(args.source / data.get("source_manifest", "manifest.json")),
                "existing dataset differs, choose a new --ckpt_name")
        print(f"Reusing verified trajectories in {rt.raw}", flush=True)
    else:
        subprocess.run(cmd, check=True)


def export_lerobot(rt, version=None, subset=None):
    args = rt.args
    managed = version is not None
    version = version or args.lerobot_version
    v3 = version == "v3.0"
    base = HOME / ("lerobot3-env" if v3 else "lerobot-env")
    override = "MILLI_LEROBOT3_PYTHON" if v3 else "MILLI_LEROBOT_PYTHON"
    python = (None if managed else args.python) or os.environ.get(override, base / ".venv/bin/python")
    target = rt.lerobot3 if v3 else rt.lerobot
    script = ROOT / "tools" / ("xpl_lerobot3.py" if v3 else "xpl_lerobot.py")
    cmd = [str(python), str(script), "--source" if v3 else "--raw",
           str(rt.lerobot if v3 else rt.raw), "--out", str(target)]
    if managed and not v3:
        cmd.extend(["--limit", str(subset)])
    if args.dry_run:
        return show(dict(command=cmd))
    if not managed:
        require(check_manifest(rt) is not None, "export standard MILLI episodes first")
    if v3:
        rt.validate_lerobot("v2.1")
    if not target.exists():
        env = dict(os.environ, PYTHONPATH=os.pathsep.join(map(str, (HOME, XPL))),
                   HF_HOME=str(base / ".cache/huggingface"), HF_HUB_OFFLINE="1", HF_DATASETS_OFFLINE="1",
                   HF_HUB_DISABLE_TELEMETRY="1", XDG_CACHE_HOME=str(base / ".cache"))
        subprocess.run(cmd, env=env, check=True)
    receipt = rt.validate_lerobot(version)
    if not managed:
        show(receipt)
    else:
        show(dict(version=version, dataset=target, frames=receipt["frames"], episodes=receipt["episodes"]))


def train_or_prepare(rt, stage):
    args = rt.args
    capabilities = catalog(XPL)["policies"][rt.name]
    managed = rt.managed_version()
    if managed and stage == "prepare":
        require(args.env_cfg_type == "milli_dual6" and args.action_type == "joint",
                "automatic LeRobot preparation requires MILLI AC-One absolute joints")
        require(not args.prepare_arg, "use a profile for custom preparation with a different split")
        data = load(rt.raw / "manifest.json") if args.dry_run and (rt.raw / "manifest.json").exists() else (
            None if args.dry_run else check_manifest(rt))
        require(args.dry_run or data, "export standard MILLI episodes first")
        count = len(data["episodes"]) if data else args.count
        require(count >= 5, "the MILLI training split requires at least five demonstrations")
        export_lerobot(rt, "v2.1", count * 4 // 5)
        if managed == "v3.0":
            export_lerobot(rt, "v3.0")
        if rt.name not in {"GR00T_N17", "Being_H05", "RISE", "LingBot_VA"}:
            if not args.dry_run:
                rt.bind_dataset()
            return show(dict(stage=stage, policy=rt.name, version=managed, train_episodes=count * 4 // 5,
                             source="managed LeRobot split", dry_run=args.dry_run))
    cmd = rt.training_argv(stage, capabilities)
    if args.dry_run:
        return show(dict(stage=stage, cwd=rt.policy, command=cmd, notes=capabilities["notes"]))
    if cmd is None:
        print(f"{rt.name} does not ship process_data.sh. Check the dataset requirements in {rt.policy}/README.md")
        return
    if stage == "prepare" and managed and rt.name == "GR00T_N17":
        require(Path(cmd[0]).is_file(), "set MILLI_LEROBOT_PYTHON for the GR00T statistics step")
    elif stage not in rt.profile:
        rt.check_python()
    manifest = check_manifest(rt)
    expected = rt.raw / "data"
    if stage not in rt.profile and stage == "prepare":
        require(expected.is_dir() and any(expected.glob("episode_*.hdf5")), f"no XPolicyLab episodes under {expected}")
    if rt.builtin and stage == "train" and stage not in rt.profile:
        require(manifest and len(manifest["episodes"]) >= 5, "the MILLI split requires at least five demonstrations")
    rt.guard_native(stage)
    processed = None
    if stage == "prepare" and stage not in rt.profile:
        if rt.name == "ACT":
            processed = rt.policy / "processed_data" / args.bench_name / args.ckpt_name / f"{args.env_cfg_type}-{args.action_type}"
        elif rt.name == "DP":
            processed = rt.policy / "data" / (rt.tag + ".zarr")
        elif rt.name == "TinyVLA":
            processed = rt.policy / "data" / rt.tag
    if processed and (processed.exists() or processed.is_symlink()):
        require(manifest and (rt.builtin or rt.name in ("ACT", "TinyVLA")),
                f"refusing to overwrite {processed}, choose a new run")
        print(f"[{rt.name}] verifying existing {processed}", flush=True)
    else:
        print(f"[{rt.name}] {stage} in {rt.policy}", flush=True)
        subprocess.run(cmd, cwd=rt.policy, env=rt.env, check=True)
    if not processed or not manifest:
        return
    if rt.name == "DP" and rt.builtin:
        subprocess.run([rt.python, ROOT / "tools/xpl_dp_train.py", "--verify_only", "--ckpt_name",
                        args.ckpt_name, "--task_name", args.task_name], cwd=rt.policy, env=rt.env, check=True)
    elif rt.name == "TinyVLA":
        subprocess.run([sys.executable, ROOT / "tools/check_xpl_tinyvla.py", "--raw", rt.raw,
                        "--processed", processed], check=True)
    elif rt.name == "ACT":
        (rt.raw / "validation.json").unlink(missing_ok=True)
        result = subprocess.check_output([sys.executable, ROOT / "tools/check_xpl_data.py", "--source",
                                         manifest["source"], "--raw", rt.raw, "--processed", processed,
                                         "--task", args.task_name])
        save(rt.raw / "validation.json", json.loads(result))
        show(json.loads(result))


def parser():
    p = argparse.ArgumentParser(prog="milli xpl", description=__doc__)
    p.add_argument("stage", choices=("tasks", "plan", "results", "list", "inspect", "export", "lerobot", "convert", "prepare", "train",
                                      "serve", "eval", "pipeline"))
    p.add_argument("--bench_name", default="MILLI", choices=["MILLI"])
    p.add_argument("--policy_name", type=token, default="ACT")
    p.add_argument("--task_name", default="lens", help="task slug or industrial number")
    p.add_argument("--ckpt_name", type=token, help="dataset / run ID. For external weights use --checkpoint")
    p.add_argument("--env_cfg_type", type=token, default="milli_dual6")
    p.add_argument("--action_type", choices=["joint", "ee"], default="joint")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--python", type=lambda x: Path(x).expanduser().absolute())
    p.add_argument("--profiles", type=Path, help="policy settings JSON indexed by adapter name")
    p.add_argument("--dry-run", action="store_true", help="display commands, without running models or changing data")
    p.add_argument("--upstream", action="store_true", help="use the native adapter scripts for conversion/training")
    p.add_argument("--prepare-arg", action="append", default=[])
    p.add_argument("--train-arg", action="append", default=[])
    p.add_argument("--device", choices=("cuda", "cpu"), default="cuda", help="DP training or serving device")
    p.add_argument("--gpu_id", default=os.environ.get("CUDA_VISIBLE_DEVICES") or "0")
    p.add_argument("--deploy", type=lambda x: Path(x).expanduser().resolve())
    p.add_argument("--checkpoint", type=Path)
    p.add_argument("--set", dest="overrides", action="append", default=[], metavar="KEY=VALUE")
    p.add_argument("--port", type=int)
    p.add_argument("--startup_timeout", type=float, default=600)
    p.add_argument("--protocol", choices=("ws", "legacy_tcp"))
    p.add_argument("--stream", action=argparse.BooleanOptionalAction, default=None)
    p.add_argument("--eval_batch", type=boolean)
    p.add_argument("--deploy_loop", action=argparse.BooleanOptionalAction, default=None)
    p.add_argument("--source", type=Path)
    p.add_argument("--count", type=int, default=40)
    p.add_argument("--epochs", type=int)
    p.add_argument("--batch_size", type=int)
    p.add_argument("--window_stride", type=int, help="DP training window stride")
    p.add_argument("--chunk_size", type=int)
    p.add_argument("--lerobot_version", choices=["v2.1", "v3.0"], default="v2.1")
    p.add_argument("--manifest", type=Path)
    p.add_argument("--out", type=Path)
    p.add_argument("--plan", type=Path)
    p.add_argument("--episodes", type=int, default=1)
    p.add_argument("--frames", type=int)
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--samples", type=int, default=1)
    p.add_argument("--threads", type=int, default=8)
    p.add_argument("--hz", type=int)
    p.add_argument("--chunk", type=int, default=12)
    p.add_argument("--stride", type=int, default=1)
    p.add_argument("--arm", type=token)
    p.add_argument("--hand", choices=["auto", "left", "right"], default="auto")
    p.add_argument("--language", default="en", choices=["en", "zh"])
    p.add_argument("--observation", default="rgb_proprio", choices=["rgb_proprio", "rgb", "proprio"])
    add_task_args(p)
    return p


def main():
    p = parser()
    args = p.parse_args()
    if args.plan and any((args.tasks, args.domain, args.seeds, args.manifest)):
        p.error("use --plan alone or specify tasks, seeds and a manifest")
    if args.stage == "tasks":
        return show(task_listing(args))
    if args.stage == "results":
        if not args.out:
            p.error("results requires --out pointing to an existing run")
        return show(summarize(args.out))
    if args.stage == "plan":
        if args.plan:
            p.error("use --out to save a new plan")
        if args.stream is None:
            args.stream = args.policy_name != "ACT"
        manifest = args.manifest
        if not manifest and args.ckpt_name:
            candidate = HOME / "data/MILLI" / args.ckpt_name / args.env_cfg_type / "manifest.json"
            if candidate.is_file():
                manifest = candidate
        spec = suite(args, load(manifest) if manifest else None)
        if args.out and not args.dry_run:
            require(not args.out.exists() and not args.out.is_symlink(), "choose a new --out file")
            save(args.out, spec)
        return show(spec)
    if args.stage == "list":
        return show(catalog(XPL))
    if args.stage in ("eval", "pipeline", "serve") and (args.tasks or args.domain):
        listing = task_listing(args)
        candidates = [r["task"] for r in listing["entries"] if r["compatible_robots"]]
        require(candidates, "no compatible task for the requested robot")
        # A server is launched once. Multi-task policies receive each episode's instruction.
        args.task_name = candidates[0]
    else:
        args.task_name = canonical_task(args.task_name)
    if args.stage == "inspect":
        args.ckpt_name = args.ckpt_name or args.task_name
    if not args.ckpt_name:
        p.error("--ckpt_name is required")
    if args.port is not None and not 1 <= args.port <= 65535:
        p.error("port must be between 1 and 65535")
    if args.device == "cpu" and (args.policy_name != "DP" or args.upstream):
        p.error("--device cpu is only implemented for DP")
    rt = Runtime(args)
    if args.stage == "lerobot":
        require((args.env_cfg_type, args.action_type) == ("milli_dual6", "joint"),
                "shared LeRobot export requires AC-One dual joint data")
        return export_lerobot(rt)
    if args.stage == "inspect":
        return show(dict(policy=rt.name, directory=rt.policy, python=rt.python,
                         python_exists=rt.python.is_file(), profile_stages=sorted(rt.profile),
                         builtin_split_trainer=rt.builtin, upstream=catalog(XPL)["policies"][rt.name],
                         dataset=rt.raw, action_dim=rt.dim, run=rt.run,
                         managed_train_split=rt.managed_version()))
    if args.stage == "pipeline" and not args.dry_run:
        cap = catalog(XPL)["policies"][rt.name]
        rt.training_argv("train", cap)
        if "train" not in rt.profile:
            rt.check_python()
            require(not (rt.policy / "checkpoints" / rt.run).exists(), "select a new run name or seed")
    if args.stage in ("export", "convert", "pipeline"):
        convert(rt)
    if args.stage in ("prepare", "convert", "pipeline"):
        train_or_prepare(rt, "prepare")
    if args.stage in ("train", "pipeline"):
        train_or_prepare(rt, "train")
    if args.stage in ("serve", "eval", "pipeline"):
        deploy(rt)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, FileNotFoundError, KeyError, TimeoutError, RuntimeError) as error:
        sys.exit(f"milli xpl: {error}")
