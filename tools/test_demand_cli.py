"""Run real sparse CLI edge cases in a private directory with an installed MILLI."""
import json
import os
import sys
from pathlib import Path
import subprocess
import tempfile

import h5py

ROOT = Path(__file__).resolve().parents[1]


def chunks(port):
    from precisionbench import Invoke
    from precisionbench.evaluation import stationary
    hold = stationary(port)

    def policy(obs):
        assert set(obs["images"]) == {"head", "left_wrist"}
        assert "right_wrist" not in obs["images"]
        assert not obs["images"]["head"].flags.writeable
        return Invoke("wait", "Keep position", 3)

    def wait(obs):
        assert set(obs["images"]) == {"left_wrist"}
        assert not obs["images"]["left_wrist"].flags.writeable
        return [hold(obs)] * 4

    wait.milli_cameras = lambda tick, allowed: ["left_wrist"]
    return policy, {"wait": wait}


def interrupted(port):
    from precisionbench.evaluation import stationary
    hold = stationary(port)

    def policy(obs):
        _ = obs["images"]["head"]
        if obs["time_s"][0] > .09:
            raise RuntimeError("intentional interruption")
        return hold(obs)

    return policy


def run(*args, expected=0):
    cli = [sys.executable, str(ROOT / "tools/windows_cli.py")] if os.name == "nt" else ["bash", "milli"]
    p = subprocess.run([*cli, *map(str, args)], cwd=ROOT, stdout=subprocess.PIPE,
                       stderr=subprocess.STDOUT, text=True, encoding="utf8")
    if p.returncode != expected:
        raise RuntimeError(p.stdout[-3000:])
    return p.stdout


def test_sparse_cli(tmp_path):
    root = tmp_path
    plan = root / "cases.json"
    out = root / "batch"
    defaults = dict(frames=8, hz=20, stride=2, width=160, samples=1, render_threads=8,
                    observation="rgb_proprio", on_demand=True)
    cases = [
        dict(number=1, seed=1000, agent="test_demand_cli:interrupted"),
        dict(track="fixed", key="base/01-ac-n00", agent="test_demand_cli:chunks",
             input_cameras=["head", "left_wrist"]),
        dict(number=1, seed=1001, agent="hold"),
    ]
    plan.write_text(json.dumps(dict(defaults=defaults, cases=cases)), encoding="utf8")
    run("eval", "--plan", plan, "--out", out, "--plugins", ROOT / "tools",
        "--video-renderer", "mujoco", "--video-width", 320, expected=2)
    run("verify-export", out, "--allow-incomplete")
    rows = json.loads((out / "records/manifest.json").read_bytes())["episodes"]
    assert len(rows) == 3
    for row in rows.values():
        raw = out / row["raw"]
        if row["declared"]["agent"].endswith(":interrupted"):
            assert row["score_status"] == "interrupted" and row["video_status"] == "partial", row
            assert json.loads((raw / "partial.json").read_bytes())["count"] == 3
            print("Interrupted after two commands, valid partial evidence only", flush=True)
            continue
        assert row["score_status"] == "scored" and row["video_status"] == "complete", row
        assert json.loads(run("audit", raw))["verified"]
        with h5py.File(raw / "observations.h5") as f:
            data = f["data"]
            assert len(data["actions"]) == 8
            if row["declared"]["agent"] == "hold":
                assert data["image_tick"][:].tolist() == [0, 8] and row["input_count"] == 0
                print("No image reads, endpoints retained, no camera video, audit passed", flush=True)
            else:
                assert data["query_tick"][:].tolist() == [0, 3, 6]
                assert data["image_tick"][:].tolist() == [0, 2, 6, 8]
                for event in json.loads(f["meta/events"][()]):
                    assert [d["cameras"] for d in event["deliveries"]] == [["head"], ["left_wrist"]]
                print("Skill dispatch, restricted cameras, truncated final chunk, audit passed", flush=True)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as directory:
        test_sparse_cli(Path(directory))
