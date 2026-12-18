"""Policy runtime discovery and recipes for the MILLI benchmark."""
import json
import os
from pathlib import Path
import re
import sys

import yaml

from milli_eval.common import load, require, sha, token

ROOT = Path(__file__).resolve().parents[1]
HOME = ROOT.parent
XPL = HOME / "XPolicyLab"
sys.path.insert(0, str(HOME))
from XPolicyLab.utils.checkpoint_resolver import resolve_checkpoint_root, build_run_dir_name, DEFAULT_EXPLICIT_KEYS
from XPolicyLab.utils.process_data import get_action_dim


def profile_for(args):
    """A profile maps policy names to executable paths, environment and argv arrays."""
    profiles = args.profiles or os.environ.get("MILLI_XPL_PROFILES")
    if profiles is None and (HOME / "milli-policies.json").exists():
        profiles = HOME / "milli-policies.json"
    profile = load(profiles).get(args.policy_name, {}) if profiles else {}
    require(isinstance(profile, dict), "profile must be an object")
    require(set(profile) <= {"python", "env", "deploy", "train", "prepare", "overrides", "server"},
            f"unknown keys in profile for {args.policy_name}")
    return profile


def rooted(value):
    path = Path(value).expanduser()
    return path if path.is_absolute() else HOME / path


class Runtime:
    def __init__(self, args):
        self.args = args
        self.name = token(args.policy_name)
        self.policy = XPL / "policy" / self.name
        if args.stage not in ("export", "lerobot"):
            require((self.policy / "model.py").is_file(), f"missing model adapter: {self.policy}")
        self.raw = HOME / "data" / args.bench_name / args.ckpt_name / args.env_cfg_type
        self.profile = p = profile_for(args)
        self.key = re.sub("[^A-Z0-9]", "_", self.name.upper())
        self.dim = get_action_dim(args.env_cfg_type, args.action_type)
        self.vars = dict(bench_name=args.bench_name, policy_name=self.name, ckpt_name=args.ckpt_name,
                         env_cfg_type=args.env_cfg_type, action_type=args.action_type, seed=args.seed,
                         action_dim=self.dim, gpu_id=args.gpu_id, task_name=args.task_name,
                         workspace=str(HOME), policy=str(self.policy), raw=str(self.raw), milli=str(ROOT))
        self.tag = build_run_dir_name(self.vars, include_seed=False)
        self.lerobot = HOME / "data/lerobot-v21" / args.ckpt_name
        self.lerobot3 = HOME / "data/lerobot-v30" / args.ckpt_name
        if self.managed_version() and args.stage in ("train", "prepare", "convert", "pipeline", "inspect"):
            self.lerobot = HOME / "data/lerobot-train-v21" / args.ckpt_name
            self.lerobot3 = HOME / "data/lerobot-train-v30" / args.ckpt_name
        self.vars.update(tag=self.tag, lerobot=str(self.lerobot), lerobot3=str(self.lerobot3))
        self.run = build_run_dir_name(self.vars)
        self.vars["run"] = self.run
        self.builtin = (not args.upstream and self.name in ("ACT", "DP")
                        and (args.env_cfg_type, args.action_type) == ("milli_dual6", "joint"))
        candidates = (self.policy / ".venv/bin/python", HOME / f"{self.name.lower()}-env/.venv/bin/python",
                      HOME / "envs" / self.name / "bin/python", self.policy / "openpi/.venv/bin/python",
                      self.policy / "gr00t_n17/.venv/bin/python")
        selected = (args.python or os.getenv("MILLI_XPL_" + self.key + "_PYTHON") or p.get("python")
                    or os.getenv(self.key + "_PYTHON"))
        if not selected and (self.name == "demo_policy" or (self.name == "TinyVLA" and args.stage in ("prepare", "convert"))):
            selected = sys.executable
        self.python = rooted(selected) if selected else next((x for x in candidates if x.is_file()), candidates[0])
        self.vars["python"] = str(self.python)
        self.env = os.environ.copy()
        # Keep the Slurm GPU mask. Never implicitly borrow another model's interpreter.
        bindir = str(self.python.parent)
        self.env.update(PATH=bindir + os.pathsep + self.env["PATH"],
                        VIRTUAL_ENV=str(self.python.parent.parent), PYTHONUNBUFFERED="1",
                        PYTHONNOUSERSITE="1", PYTHONDONTWRITEBYTECODE="1",
                        MILLI_XPL_HOME=str(HOME), MILLI_XPL_DATA=str(self.raw),
                        ACT_ACTION_DIM=str(self.dim))
        self.env["PYTHONPATH"] = os.pathsep.join(str(x) for x in
                (HOME, XPL, self.policy, self.policy / "detr", self.policy / "src") if x.is_dir())
        if self.builtin or self.name == "demo_policy":
            env_root = self.python.parent.parent.parent
            if env_root == HOME / f"{self.name.lower()}-env":
                self.env.update(TORCH_HOME=str(env_root / ".cache/torch"),
                                XDG_CACHE_HOME=str(env_root / ".cache"),
                                MPLCONFIGDIR=str(env_root / ".cache/matplotlib"),
                                IPYTHONDIR=str(env_root / ".cache/ipython"),
                                NUMBA_CACHE_DIR=str(env_root / ".cache/numba"))
            if self.name == "DP" and args.device == "cpu":
                self.env.update(OMP_NUM_THREADS="4", MKL_NUM_THREADS="4", OPENBLAS_NUM_THREADS="1")
        if args.device == "cpu":
            self.env["CUDA_VISIBLE_DEVICES"] = ""
        elif args.gpu_id:
            self.env["CUDA_VISIBLE_DEVICES"] = args.gpu_id
        self.env.setdefault("TINYVLA_PROCESS_WORKERS", str(min(int(os.getenv("SLURM_CPUS_PER_TASK", "4")), 8)))
        self.env.setdefault("WANDB_MODE", "disabled")
        self.env.setdefault("WANDB_DISABLED", "true")
        for k, v in p.get("env", {}).items():
            self.env[k] = str(v).format_map(self.vars)

    def check_python(self):
        require(self.python.is_file() and os.access(self.python, os.X_OK),
                f"{self.name} environment missing. Set MILLI_XPL_{self.key}_PYTHON, --python or a profile. "
                f"See {self.policy}/README.md")

    def recipe(self, stage, fields=None):
        template = self.profile.get(stage)
        if template is None:
            return None
        require(isinstance(template, list) and template and all(isinstance(s, str) for s in template),
                f"{stage} profile must be a nonempty argv array")
        data = {**self.vars, **(fields or {})}
        return [s.format_map(data) for s in template]

    def training_argv(self, stage, capabilities):
        args = self.args
        extra = args.prepare_arg if stage == "prepare" else args.train_arg
        custom = self.recipe(stage)
        if custom:
            return custom + extra
        if self.name == "GR00T_N17" and stage == "prepare" and self.managed_version():
            require(not extra, "GR00T_N17 uses the verified MILLI training split")
            python = os.environ.get("MILLI_LEROBOT_PYTHON", HOME / "lerobot-env/.venv/bin/python")
            return [str(python), str(ROOT / "tools/xpl_groot.py"),
                    "--dataset-path", str(HOME / "data/lerobot-train-groot" / self.tag)]
        if self.name == "SmolVLA" and stage == "train":
            require(not extra and args.epochs is None and args.chunk_size is None and args.window_stride is None,
                    "SmolVLA uses the LeRobot step schedule. Set MILLI_SMOLVLA_STEPS or supply a profile")
            require(args.action_type == "joint" and args.env_cfg_type == "milli_dual6", "expected dual joint data")
            base = self.env.get("MILLI_SMOLVLA_BASE", str(self.policy / "checkpoints/shared/smolvla_base"))
            rename = {f"observation.images.cam_{view}": f"observation.images.camera{i}"
                      for i, view in enumerate(("high", "left_wrist", "right_wrist"), 1)}
            # Keep the upstream camera mapping. Use the local dataset and disable Hub uploads.
            return [str(self.python), "-m", "lerobot.scripts.lerobot_train", f"--policy.path={base}",
                    "--policy.push_to_hub=false", "--policy.adapt_to_pi_aloha=false",
                    f"--dataset.repo_id={self.lerobot3.name}", f"--dataset.root={self.lerobot3}",
                    "--dataset.video_backend=pyav", "--policy.device=cuda", "--wandb.enable=false",
                    f"--output_dir={self.policy / 'checkpoints' / self.run}", f"--job_name={self.run}",
                    f"--batch_size={args.batch_size or 8}", "--num_workers=4", f"--seed={args.seed}",
                    f"--steps={self.env.get('MILLI_SMOLVLA_STEPS', '100000')}",
                    "--rename_map=" + json.dumps(rename)]
        if self.builtin and stage == "train":
            cmd = [self.python, "-u", ROOT / "tools" / f"xpl_{self.name.lower()}_train.py",
                   "--bench_name", args.bench_name, "--ckpt_name", args.ckpt_name, "--seed", str(args.seed)]
            if args.device == "cpu":
                require(self.name == "DP", "CPU mode is available for the DP trainer")
                cmd.extend(["--device", "cpu"])
            if args.epochs is not None:
                cmd.extend(["--epochs", str(args.epochs)])
            if args.batch_size is not None:
                cmd.extend(["--batch_size", str(args.batch_size)])
            if args.chunk_size is not None:
                require(self.name == "ACT", "--chunk_size is specific to the ACT trainer")
                cmd.extend(["--chunk_size", str(args.chunk_size)])
            require(not extra, "use named training flags for the built-in split trainers")
            if args.window_stride is not None:
                require(self.name == "DP" and args.window_stride > 0, "DP requires a positive window stride")
                cmd.extend(["--window_stride", str(args.window_stride)])
            return list(map(str, cmd))
        step = "process_data" if stage == "prepare" else "train"
        status = capabilities[step]
        if status == "missing" and stage == "prepare":
            return None
        msg = f"{self.name} {step}.sh [{status}]. {capabilities['notes']} See {self.policy}/README.md"
        require(status not in ("missing", "stub"), msg + " Provide an explicit profile if you have an external implementation.")
        require(status != "unknown" or args.upstream, msg + " Review first, then use --upstream or supply a profile.")
        allowed = capabilities.get("can_pass_standard_args", {}).get(step, False)
        require(status != "custom" or allowed, msg + " Configure a profile with the appropriate native command.")
        if stage == "train" and extra:
            if self.name in {"AHA_WAM", "FastWAM", "H_RDT", "Mem_0"}:
                require(len(extra) == 1, "this adapter accepts exactly one additional positional argument")
            else:
                require(self.name in {"A1", "Abot_M0", "GalaxeaVLA", "RISE", "StarVLA"},
                        "this train.sh does not forward extra arguments. Use a profile")
        if stage == "train" and any(x is not None for x in (args.epochs, args.batch_size, args.chunk_size, args.window_stride)):
            raise ValueError("Use the model's --train-arg or profile for native hyperparameters")
        cmd = ["bash", step + ".sh", args.bench_name, args.ckpt_name, args.env_cfg_type, args.action_type]
        if stage == "train":
            cmd.extend([str(args.seed), args.gpu_id])
        manifest = self.raw / "manifest.json"
        if manifest.is_file():
            data = load(manifest)
            if stage == "prepare" and self.name in {
                "TinyVLA", "Pi_0", "Pi_05", "Pi_0_Fast", "A1", "GO1"
            }:
                # Without a task filter TinyVLA mixes every sibling experiment into this one.
                require(not extra, "raw tasks, counts and frame rates are bound to the MILLI manifest")
                cmd.extend([str(len(data["episodes"])), args.ckpt_name])
                if self.name in ("A1", "GO1"):
                    cmd.append(str(data["frequency"]))
            if self.name == "GO1":
                self.env["CTRL_FREQ"] = str(data["frequency"])
        return cmd + extra

    def managed_version(self):
        if self.args.upstream or "prepare" in self.profile or "train" in self.profile:
            return None
        if self.name in {"GalaxeaVLA", "InternVLA_A1", "SmolVLA", "DreamZero"}:
            return "v3.0"
        if self.name in {"RISE", "Being_H05", "AHA_WAM", "Abot_M0", "LingBot_VA",
                         "LingBot_VLA", "GR00T_N17"}:
            return "v2.1"

    def bind_dataset(self):
        """Pin the adapter to the training split. Explicit profiles can bring separate datasets."""
        ver = self.managed_version()
        if not ver:
            return
        require((self.args.action_type, self.args.env_cfg_type) == ("joint", "milli_dual6"),
                "managed LeRobot requires AC-One dual joint actions")
        self.validate_lerobot(ver)
        src = self.lerobot3 if ver == "v3.0" else self.lerobot
        key = {"RISE": "RISE_RAW_DATASET", "Being_H05": "LEROBOT_DATA_PATH",
               "AHA_WAM": "AHA_WAM_TRAIN_DATASET_DIR", "GalaxeaVLA": "GALAXEA_DATASET_DIR",
               "LingBot_VA": "LINGBOT_VA_SOURCE_DATASET", "DreamZero": "LEROBOT_DATA_PATH"}.get(self.name)
        if key:
            self.env[key] = str(src)
        if self.name == "GalaxeaVLA":
            require((src / "meta/tasks.parquet").is_file(), "missing Galaxea task metadata")
            self.env["GALAXEA_FM_DATASET_STATS_CACHE_DIR"] = str(self.policy / ".cache/milli" / self.tag)
        elif self.name == "InternVLA_A1":
            self.env.update(INTERNVLA_REPO_ID=src.name, HF_LEROBOT_HOME=str(src.parent))
        elif self.name == "LingBot_VLA":
            from xpl_lingbot import prepare_lingbot
            stats = prepare_lingbot(self.raw, HOME / "data/lingbot-vla" / src.name / "norm_stats.json")
            self.env.update(LINGBOT_VLA_DATA_PATH=str(src), LEROBOT_DATASET_REPO_ID=src.name,
                            XPOLICYLAB_LEROBOT_DATA_ROOT=str(src.parent), LINGBOT_VLA_NORM_STATS_FILE=str(stats))
        elif self.name == "Abot_M0":
            from xpl_abot import prepare_abot
            view = prepare_abot(src, HOME / "data/lerobot-train-abot" / src.name)
            self.env.update(ABOT_DATA_ROOT=str(view.parent), ABOT_DATASET_REPO=view.name, ABOT_PREPARE_SCRIPT="")
        elif self.name == "GR00T_N17":
            from xpl_groot import prepare_groot
            view = prepare_groot(src, HOME / "data/lerobot-train-groot" / self.tag)
            self.env.update(GR00T_LEROBOT_HOME=str(view.parent))
            self.env["PYTHONPATH"] = str(self.policy / "gr00t_n17") + os.pathsep + self.env["PYTHONPATH"]
        elif self.name == "DreamZero":
            self.env.update(DREAMZERO_NATIVE_DOJO_ACTION="true", DREAMZERO_FPS="10",
                            DREAMZERO_DATA_CONFIG="dreamzero/robodojo_native_relative", PYTHON=str(self.python))

    def guard_native(self, stage):
        """Refuse destructive defaults or fallback to a different benchmark's inputs."""
        args = self.args
        if stage in self.profile:
            return
        converted = self.policy / "data" / self.tag
        if args.ckpt_name == "cotrain" and self.name in {"Dexbotic_DM0", "Xiaomi_Robotics_0", "Spirit_v15"}:
            raise ValueError("cotrain scans other datasets. Use an isolated MILLI profile")
        if stage == "train":
            require(args.action_type == "joint" or self.name not in {"FastWAM", "GO1", "H_RDT"},
                    "the native training script assumes joint dimensions, supply an ee profile")
            dest = self.policy / "checkpoints" / self.run
            require(not dest.exists() and not dest.is_symlink(),
                    f"checkpoint already exists: {dest}. Use a new seed or name")
            if self.name == "H_RDT":
                raise ValueError("H_RDT defaults to all tasks and shared statistics. Supply an isolated train profile")
            if self.name == "X_VLA":
                require(self.env.get("XVLA_META_PATH"), "set XVLA_META_PATH to MILLI metadata")
        for name, key in {"Dexbotic_DM0": "DM0_RAW_DATA_ROOT", "Xiaomi_Robotics_0": "XR0_RAW_DATA_ROOT",
                          "Spirit_v15": "SPIRIT_RAW_DATA_ROOT"}.items():
            if self.name == name:
                self.env.setdefault(key, str(HOME / "data"))
        if self.name == "RDT_1B":
            self.env.setdefault("RAW_DATA_ROOT", str(self.raw.parent))
        if stage == "prepare" and self.name in {"RDT_1B", "Dexbotic_DM0", "Xiaomi_Robotics_0", "Spirit_v15"}:
            require(not converted.exists() and not converted.is_symlink(), f"do not overwrite {converted}")
        if self.name == "GigaWorldPolicy":
            self.env.setdefault("XPOLICYLAB_ROOT", str(HOME))
            self.env.setdefault("GIGAWORLD_DATA_DIR", str(converted))
            if stage == "prepare":
                require(not converted.exists() and not converted.is_symlink(),
                        f"upstream script overwrites {converted}, use a new name")
        if self.name == "SmolVLA" and stage == "train":
            self.validate_lerobot("v3.0")
            base = Path(self.env.get("MILLI_SMOLVLA_BASE", self.policy / "checkpoints/shared/smolvla_base"))
            require((base / "config.json").is_file(), "set MILLI_SMOLVLA_BASE to local LeRobot SmolVLA weights")
        if self.name == "LingBot_VA":
            self.env.setdefault("LINGBOT_VA_DATASET_PATH", str(converted))
        self.bind_dataset()
        if self.name == "GR00T_N17" and stage == "train" and self.managed_version():
            meta = Path(self.env["GR00T_LEROBOT_HOME"]) / self.tag / "meta"
            require(all((meta / k).is_file() for k in ("stats.json", "relative_stats.json")),
                    "run the GR00T_N17 prepare stage with the GR00T environment first")
        if self.name == "DreamZero" and not self.managed_version() and stage == "train":
            require(self.env.get("LEROBOT_DATA_PATH"), "DreamZero requires an explicit dataset in upstream mode")

    def validate_lerobot(self, version):
        target = self.lerobot if version == "v2.1" else self.lerobot3
        receipt = target / "milli_provenance.json"
        require(receipt.is_file(), f"run the lerobot stage for {self.args.ckpt_name} --lerobot_version {version}")
        check = load(receipt)
        manifest = self.raw / "manifest.json"
        data = load(manifest)
        rows = data["episodes"]
        if target.parent.name in ("lerobot-train-v21", "lerobot-train-v30"):
            require(data["config"] == "milli_dual6" and data["frequency"] == 10 and len(rows) >= 5,
                    "expected at least five MILLI dual-arm demonstrations")
            rows = rows[:len(rows) * 4 // 5]
        info = load(target / "meta/info.json")
        require(info["codebase_version"] == version and info["robot_type"] == "milli_dual6"
                and info["fps"] == 10 and info["total_episodes"] == len(rows)
                and info["total_frames"] == sum(r["frames"] for r in rows), "LeRobot metadata mismatch")
        require(check["verified"] and check["manifest_sha256"] == sha(manifest)
                and check["seeds"] == [r["seed"] for r in rows]
                and check["episodes"] == len(rows) and check["codebase_version"] == version
                and (target / "meta/info.json").is_file(), "wrong or partial LeRobot split")
        if version == "v3.0":
            require(check["parent_sha256"] == sha(self.lerobot / "milli_provenance.json"),
                    "changed LeRobot v2.1 source metadata")
        return check

    def deployment(self):
        """Use the upstream resolver and per-run deploy.yml when available."""
        args = self.args
        cfg = {k: self.vars[k] for k in ("bench_name", "policy_name", "task_name", "ckpt_name",
                                         "env_cfg_type", "action_type", "action_dim", "seed")}
        if args.checkpoint:
            cfg["ckpt_name"] = str(args.checkpoint.expanduser().resolve())
        checkpoint = resolve_checkpoint_root(cfg, self.policy / "checkpoints",
                                             policy_dir=self.policy, must_exist=False)
        deploy = args.deploy or self.profile.get("deploy")
        path = rooted(deploy) if deploy else checkpoint / "deploy.yml"
        if not deploy and not path.is_file():
            path = self.policy / "deploy.yml"
        settings = yaml.safe_load(path.read_text())
        require(settings["policy_name"] == self.name, f"policy_name mismatch in {path}")
        extra = dict(self.profile.get("overrides", {}))
        if self.name == "DreamZero" and self.managed_version() and not deploy and not args.checkpoint:
            extra.setdefault("native_dojo_action", True)
            extra.setdefault("ctrl_freq", 10)
        if self.name == "LingBot_VLA":
            extra.setdefault("env_cfg", args.env_cfg_type)
        for item in args.overrides:
            key, sep, val = item.partition("=")
            require(sep and re.fullmatch("[A-Za-z_][A-Za-z0-9_]*", key), f"invalid override {item}")
            try:
                extra[key] = json.loads(val)
            except ValueError:
                extra[key] = val
        require(not (set(extra) & (set(cfg) | {"port", "host", "protocol", "ckpt_dir"})),
                "Use dedicated options for model identity, server and checkpoint")
        settings.update(extra)
        # Do not silently load another benchmark's hardcoded weights.
        for key in DEFAULT_EXPLICIT_KEYS:
            if key not in extra and settings.get(key):
                extra[key] = settings[key] if deploy and not args.checkpoint else None
        cfg.update(extra)
        if any(cfg.get(k) for k in DEFAULT_EXPLICIT_KEYS):
            require(not args.checkpoint, "pick --checkpoint or an explicit deployment override")
            checkpoint = resolve_checkpoint_root(cfg, self.policy / "checkpoints",
                                                 policy_dir=self.policy, must_exist=False)
        if args.checkpoint and not args.dry_run:
            require(checkpoint.exists(), f"missing --checkpoint {checkpoint}")
        if self.name == "LingBot_VLA" and not cfg.get("checkpoint_path"):
            nested = [(int(child.name[12:]), child / "hf_ckpt")
                      for child in (checkpoint / "checkpoints").glob("global_step_*")
                      if child.name[12:].isdigit() and (child / "hf_ckpt").is_dir()]
            model = max(nested)[1] if nested else checkpoint
            if not args.dry_run and "server" not in self.profile:
                require(model.is_dir() and (model.parents[2] / "lingbotvla_cli.yaml").is_file(),
                        "LingBot requires a run with lingbotvla_cli.yaml and a global_step_*/hf_ckpt directory")
            cfg["checkpoint_path"] = str(model)
        cfg["ckpt_dir"] = str(checkpoint)
        args.protocol = args.protocol or settings.get("protocol", "ws")
        require(args.protocol in ("ws", "legacy_tcp"), "unsupported server protocol")
        if args.eval_batch is None:
            args.eval_batch = settings.get("eval_batch", False)
        require(isinstance(args.eval_batch, bool), "expected boolean eval_batch")
        cfg["eval_batch"] = args.eval_batch
        if args.stream is None:
            args.stream = self.name != "ACT"
        return checkpoint, path, cfg

    def server_argv(self, port, checkpoint, deploy, cfg):
        custom = self.recipe("server", dict(port=port, host="127.0.0.1", checkpoint=str(checkpoint),
                                            deploy=str(deploy), protocol=self.args.protocol))
        if custom:
            return custom
        entry = XPL / "setup_policy_server.py"
        if self.name == "DP" and self.args.device == "cpu":
            require(self.args.protocol == "ws", "DP CPU serving requires WebSocket")
            entry = ROOT / "tools/xpl_dp_cpu.py"
        return [str(self.python), "-u", str(entry), "--config_path", str(deploy),
                "--protocol", self.args.protocol, "--host", "127.0.0.1", "--port", str(port),
                "--overrides", *(f"{k}={v!r}" for k, v in cfg.items())]

    def provenance(self, checkpoint, deploy, cfg):
        info = dict(bench_name="MILLI", policy=self.name, checkpoint=checkpoint.name,
                    checkpoint_verified=False, deploy_sha256=sha(deploy), protocol=self.args.protocol,
                    eval_batch=self.args.eval_batch, action_type=cfg["action_type"],
                    env_cfg_type=cfg["env_cfg_type"], seed=cfg["seed"])
        manifest = self.raw / "manifest.json"
        if manifest.is_file():
            info["manifest_sha256"] = sha(manifest)
        if "server" in self.profile:
            info["custom_server"] = True
            return info
        if self.name in ("ACT", "DP") and (checkpoint / "complete.json").exists():
            done = load(checkpoint / "complete.json")
            run = load(checkpoint / "train.json")
            require(run["manifest_sha256"] == info.get("manifest_sha256"), "training manifest changed")
            require(load(manifest)["task"] == self.args.task_name, "training task mismatch")
            require(run["seed"] == self.args.seed, "checkpoint seed mismatch")
            filename = done.get("weights", "policy_last.ckpt")
            require(Path(filename).name == filename and sha(checkpoint / filename) == done["sha256"],
                    "checkpoint digest mismatch")
            if self.name == "ACT":
                require(done["stats_sha256"] == sha(checkpoint / "dataset_stats.pkl"), "ACT statistics changed")
                info["stats_sha256"] = done["stats_sha256"]
            else:
                cfg["checkpoint_num"] = int(Path(filename).stem)
            info.update(checkpoint_sha256=done["sha256"], weights=filename, checkpoint_verified=True)
        elif self.name in ("ACT", "DP") and self.builtin and not self.args.checkpoint and not self.args.deploy:
            raise ValueError(f"no completed {self.name} run in {checkpoint}. Use --checkpoint for external weights")
        return info
