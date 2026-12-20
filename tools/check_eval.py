"""MILLI evaluation regression tests. Run with 'milli python tools/check_eval.py'."""
import csv
import io
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

import h5py
import numpy as np

from milli_eval.bundle import plan_at
from milli_eval.cli import entry, initialize
from milli_eval.common import ROOT, load, local, require_names, save, sha, token
from milli_eval.evidence import Evidence, frame_ticks
from milli_eval.ledger import counts, table
from milli_eval.video import encode, verify_file

INTEGRATION = "--integration" in sys.argv or "--rgb" in sys.argv
RGB = "--rgb" in sys.argv


class EvalUnit(unittest.TestCase):
    def test_resampling(self):
        self.assertEqual(frame_ticks([i*20_000 for i in range(751)], 25), list(range(0, 750, 2)))
        self.assertEqual(frame_ticks([0, 50_000, 100_000, 150_000], 25), [0, 1, 2])
        self.assertEqual(frame_ticks([0, 29_000, 63_000, 91_000, 137_000], 25), [0, 1, 2, 3])
        self.assertEqual(frame_ticks([0, 0], 25), [0])
        with self.assertRaises(ValueError):
            frame_ticks([0, 0, 1], 25)

    def test_vfr_and_integrity(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/"中文 demo"/"head.mp4"
            rgb = np.zeros((37, 51, 3), np.uint8)
            info = encode(path, [120_000, 222_222, 450_000], 500_000, [rgb, rgb+100, rgb+220])
            self.assertEqual(info["pts_us"], [0, 102_222, 330_000])
            self.assertEqual(info["offset_us"], 120_000)
            self.assertEqual((info["height"], info["width"]), (38, 52))
            self.assertEqual(info["duration_us"], 380_000)
            verify_file(path, info)
            with self.assertRaises(ValueError):
                encode(path, [0, 40_000], 80_000, [rgb])
            self.assertEqual(info["sha256"], sha(path))
            with self.assertRaises(ValueError):
                verify_file(path, dict(info, pts_us=[0, 100_000, 330_000]))
            path.write_bytes(path.read_bytes()[:-10])
            with self.assertRaises(ValueError):
                verify_file(path, info)
            zero = encode(path, [0], 0, [rgb])
            self.assertEqual(zero["duration_us"], zero["display_tail_us"])
            self.assertEqual(zero["frames"], 1)

    def test_input_reuse_and_negative_index(self):
        ev = Evidence()
        ev.available = ev.allowed = ("head", "left_wrist")
        ev.states = None
        ev.times = [0, 50_000, 100_000, 150_000]
        ev.data = {"observations/exposure_s": np.array([[0.], [0.], [.1], [.1]]),
                   "image_index": np.array([0, 0, 1, 1]), "image_tick": np.array([0, 2]),
                   "query_tick": np.array([0, 1, 2]), "images": {"head": [0, 1], "left_wrist": [0, 1]}}
        ev.clock = np.array(ev.times)/1e6
        calls = [dict(tick=i, deliveries=[dict(role="policy", cameras=[k])])
                 for i, k in enumerate(("head", "head", "left_wrist"))]
        ev.requests(calls)
        self.assertEqual([q["frame_ref"] for q in ev.frames["head"]], [0, 0])
        self.assertEqual(ev.frames["left_wrist"][0]["time_us"], 100_000)
        ev.data["image_index"][0] = -1
        with self.assertRaises(ValueError):
            ev.requests(calls)

    def test_safe_paths(self):
        for name in ("NUL", "com1", "..", "a/b", "x\\y", ":x", "bad\n"):
            with self.assertRaises(ValueError):
                token(name)
        with self.assertRaises(ValueError):
            require_names(("head", "HEAD"))
        with TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                local(tmp, "records/../unsafe")
            job = entry("random", dict(number=1, arm="ac", seed=1000))
            root = Path(tmp)/"never-written"
            with self.assertRaises(ValueError):
                initialize(root, [job, job], {})
            self.assertFalse(root.exists())

    def test_incomplete_and_fault_scoring(self):
        positive = dict(strict=True, score_status="scored")
        failed = dict(strict=False, score_status="scored")
        result = counts([positive, failed, dict(score_status="error")])
        self.assertIsNone(result["strict_rate"])
        self.assertEqual((result["lower"], result["upper"]), (1/3, 2/3))
        self.assertEqual(counts([failed])["strict_rate"], 0)
        split = counts([dict(failed, split="fault")])
        self.assertIsNone(split["strict_rate"])
        self.assertEqual(split["invalid_rejected"], 1)
        csv_text = table([dict(method="=1+1", strict=False, episode_id="rj45/seed-1")], "id")
        item = next(csv.DictReader(io.StringIO(csv_text.lstrip("\ufeff"))))
        self.assertEqual(item["method"], "'=1+1")
        self.assertEqual(item["strict"], "false")


def run(*args, expected=0):
    launcher = [str(ROOT/"milli.cmd")] if os.name == "nt" else ["bash", str(ROOT/"milli")]
    proc = subprocess.run([*launcher, *map(str, args)], cwd=ROOT, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, encoding="utf8", errors="replace")
    if (expected is None and proc.returncode == 0) or (expected is not None and proc.returncode != expected):
        raise AssertionError(f"unexpected exit {proc.returncode} in {args!r}\n"+proc.stdout[-2200:])
    return proc.stdout


@unittest.skipUnless(INTEGRATION, "use --integration for installed-engine tests")
class Installed(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(prefix="milli-eval-")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.root = self.tmp/"run 演示"

    def test_round_trip_and_repair(self):
        root = self.root
        args = ["test", 1, root, "--seed", 1000, "--agent", "hold", "--frames", 4, "--videos",
                "--video-renderer", "mujoco", "--video-width", 320, "--video-threads", 1]
        if RGB:
            args.extend(["--observation", "rgb_proprio", "--input-cameras", "head,left_wrist",
                         "--samples", 1, "--width", 160, "--stride", 2])
        else:
            args.extend(["--observation", "proprio"])
        run(*args)
        run("verify-export", root)
        self.assertEqual({x.name for x in root.iterdir()},
                         {"report.html", "summary.json", "evaluation.json", "episodes.csv", "videos", "records"})
        self.assertIn('href="evaluation.json"', (root/"report.html").read_text("utf8"))
        detail = load(root/"evaluation.json")
        checks = detail["episodes"]["rj45/seed-1000"]["checks"]
        self.assertEqual(checks["pins"]["group"], "insertion")
        self.assertEqual(checks["latch"]["group"], "locking")
        self.assertTrue(checks["pins"]["requirement"])
        self.assertEqual(detail["summary"]["groups"], load(root/"summary.json")["milli"]["groups"])
        raw = local(root, plan_at(root)["cases"][0]["raw"])
        evidence = {x.name: sha(x) for x in raw.iterdir()}
        m = load(root/"records/manifest.json")["episodes"]["rj45/seed-1000"]["media"]
        self.assertEqual(m["global_video"]["verified_states"], 5)
        self.assertEqual(set(m["inputs"]), {"head", "left_wrist"} if RGB else set())
        review = local(root, m["global_video"]["path"])
        if RGB:
            self.assertEqual([q[2] for q in m["queries"]], [0, 0, 100_000, 100_000])
            wrist = local(root, m["inputs"]["left_wrist"]["path"])
            wrist.unlink()
            old = review.stat().st_mtime_ns
            run("verify-export", root, expected=None)
            run("export", "--resume", root, "--only", "report", expected=2)
            self.assertFalse(wrist.exists())
            run("export", "--resume", root)
            self.assertTrue(wrist.is_file())
            self.assertEqual(old, review.stat().st_mtime_ns)
        review.write_bytes(b"truncated")
        run("verify-export", root, expected=None)
        run("export", "--resume", root)
        run("verify-export", root)
        self.assertEqual(evidence, {x.name: sha(x) for x in raw.iterdir()})
        run("audit", root)
        run("record-info", root)
        summary = root/"summary.json"
        data = load(summary)
        save(summary, dict(data, scored_rollouts=900))
        run("verify-export", root, expected=None)
        run("export", "--resume", root, "--only", "report")
        run("verify-export", root)
        self.assertEqual(detail, load(root/"evaluation.json"))
        with h5py.File(raw/"states.h5", "r+") as s:
            s["state"][1, 0] += .01
        run("verify-export", root, expected=None)
        run("export", "--resume", root, expected=None)

    def test_interruption_and_frozen_plan(self):
        (self.tmp/"stop_after.py").write_text(
            "from precisionbench.evaluation import stationary\n"
            "def make(port):\n"
            "    hold = stationary(port)\n"
            "    def act(obs):\n"
            "        if obs['time_s'][0] > .09: raise RuntimeError('intentional test stop')\n"
            "        return hold(obs)\n"
            "    return act\n", encoding="utf8")
        plan = self.tmp/"plan.json"
        save(plan, dict(defaults=dict(frames=4, observation="proprio"),
                        cases=[dict(number=1, seed=1000, agent="stop_after:make"),
                               dict(number=2, seed=1003, agent="hold")]))
        run("eval", "--plan", plan, "--out", self.root, "--plugins", self.tmp, "--video-width", 320,
            "--video-renderer", "mujoco", expected=2)
        run("verify-export", self.root, "--allow-incomplete")
        summary = load(self.root/"summary.json")
        self.assertEqual(summary["scored_rollouts"], 1)
        detail = load(self.root/"evaluation.json")
        self.assertEqual(detail["summary"]["scored"], 1)
        stopped = detail["episodes"]["rj45/seed-1000"]
        self.assertEqual(stopped["functional"], "UNKNOWN")
        self.assertTrue(stopped["outcome_reason"])
        self.assertEqual(stopped["failure_reasons"], {})
        self.assertIsNone(stopped["checks"]["pins"]["actual"])
        self.assertIsNone(summary["by_variant"]["default"]["functional_rate"])
        row = load(self.root/"records/manifest.json")["episodes"]["rj45/seed-1000"]
        self.assertEqual((row["score_status"], row["video_status"]), ("interrupted", "partial"))
        frozen = self.root/"records/plan.json"
        cfg = load(frozen)
        cfg["cases"][0]["seed"] += 1
        save(frozen, cfg)
        run("export", "--resume", self.root, expected=None)

    def test_native_zero_duration(self):
        (self.tmp/"far.py").write_text(
            "def make(port):\n    return lambda obs: [1.2,1.1,1.3,0.,0.,0.,1.,.02]\n", encoding="utf8")
        run("run", "base/02-ac-n00", self.root, "--agent", "far:make", "--plugins", self.tmp,
            "--action", "pose_base", "--video-renderer", "mujoco", "--video-width", 320)
        run("verify-export", self.root)
        row = next(iter(load(self.root/"records/manifest.json")["episodes"].values()))
        self.assertEqual(row["fault"], "unreachable_pose")
        self.assertEqual(row["duration_s"], 0)
        self.assertEqual(row["media"]["global_video"]["frames"], 1)

    def test_everyday_zero_duration(self):
        (self.tmp/"far.py").write_text(
            "def make(port):\n"
            "    def far(obs):\n"
            "        if port.cameras: assert obs['images']['head'].shape == (72,96,3)\n"
            "        return [1.2,1.1,1.3,0.,0.,0.,1.,.02]*(len(port.low)//8)\n"
            "    return far\n",
            encoding="utf8")
        sensors = (["--observation", "rgb_proprio", "--width", 96, "--samples", 1, "--on-demand"]
                   if RGB else ["--observation", "proprio"])
        run("life", "test", "earbuds", self.root, "--arm", "ac", "--seed", 0,
            "--agent", "far:make", "--plugins", self.tmp, "--action", "pose_base",
            "--render-threads", 1, "--video-renderer", "mujoco", "--video-width", 320, *sensors)
        run("verify-export", self.root)
        raw = local(self.root, plan_at(self.root)["cases"][0]["raw"])
        run("life", "audit", raw)
        if RGB:
            run("life", "audit", raw, "--with-images")
            with h5py.File(raw/"observations.h5") as f:
                self.assertEqual(f["data/image_tick"][:].tolist(), [0])
                self.assertEqual(f["data/image_index"][:].tolist(), [0, 0])
        row = next(iter(load(self.root/"records/manifest.json")["episodes"].values()))
        self.assertEqual((row["fault"], row["duration_s"], row["arm"]), ("unreachable_pose", 0, "both"))
        self.assertEqual(row["media"]["global_video"]["frames"], 1)
        self.assertEqual(load(raw/"result.json")["forces"]["samples"], 0)
        with np.load(raw/"trace.npz", allow_pickle=False) as trace:
            np.testing.assert_array_equal(trace["time"], [0., 0.])
            np.testing.assert_array_equal(trace["qpos"][0], trace["qpos"][1])
        e = next(iter(load(self.root/"evaluation.json")["episodes"].values()))
        self.assertEqual((e["functional"], e["episode_score"], e["score_reason"]), ("NOT_REACHED", 0., "motion_stop"))


if __name__ == "__main__":
    unittest.main(argv=[v for v in sys.argv if v not in ("--integration", "--rgb")], verbosity=2)
