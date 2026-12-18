"""Bind local ACT weights to a MILLI evaluation plan before launching workers."""
import os
from pathlib import Path

from milli_eval.common import load, require, sha
from .ac_one import VIEWS


def configure(args, doc):
    require(args.checkpoint is not None, "--policy lerobot requires --checkpoint")
    path = args.checkpoint.resolve(strict=True)
    executable = args.lerobot_python or os.environ.get("MILLI_LEROBOT_PYTHON")
    require(executable, "Set --lerobot-python or MILLI_LEROBOT_PYTHON")
    # Do not resolve the interpreter symlink: that would bypass the venv.
    python = Path(executable).absolute()
    require(python.is_file(), f"Missing interpreter: {python}")
    config = load(path / "config.json")
    require(config["type"] == "act" and config["output_features"]["action"]["shape"] == [14],
            "Expected ACT with a 14-D action")
    features = config["input_features"]
    require(features["observation.state"]["shape"] == [14] and
            all(features[f"observation.images.{view}"]["shape"] == [3, 480, 640] for view in VIEWS),
            "Expected AC-One state and three 640x480 cameras")
    for name in ("policy_preprocessor.json", "policy_postprocessor.json"):
        require((path / name).is_file(), f"Missing {name}")
    digest = sha(path / "model.safetensors")
    require(doc.get("checkpoint_sha256", digest) == digest, "Checkpoint does not match plan")
    doc.setdefault("checkpoint", "act-" + digest[:12])
    doc["checkpoint_sha256"] = digest
    args.agent = "milli_lerobot.policy:make"
    os.environ.update(MILLI_ACT_CHECKPOINT=str(path), MILLI_LEROBOT_PYTHON=str(python))
