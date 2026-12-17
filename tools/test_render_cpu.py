"""Exercise worker affinity without pinning the test process or requiring Blender."""
from pathlib import Path
import json
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "engine"), str(ROOT / "tools")]
import arm_camera
import render_cpu as cpu


class BlenderLaunch(unittest.TestCase):
    def test_sizing_before_blender(self):
        cfg = {"exe": "blender", "site": "/test/site"}
        with TemporaryDirectory() as folder:
            for scene, args in (("scene.json", ["-u", "worker.py", folder, "sight"]),
                                ("config.json", ["worker.py", folder])):
                for n in (1, 2, 4, 8):
                    path = Path(folder) / scene
                    path.write_text(json.dumps({"threads": n}))
                    cmd = arm_camera.worker(cfg, args, arm_camera.worker_threads(args))
                    self.assertEqual(cmd[cmd.index("-t")+1], str(n))
                    self.assertEqual(cmd[-len(args):], args)
                    path.unlink()
        self.assertEqual(arm_camera.worker_threads(["--check"]), 1)

    def test_invalid_thread_count(self):
        with TemporaryDirectory() as folder:
            for n in (False, 0, -2, 65, 2.5, "4"):
                (Path(folder)/"scene.json").write_text(json.dumps({"threads": n}))
                with self.assertRaises(ValueError):
                    arm_camera.worker_threads(["-u", "worker.py", folder])

    def test_plan_preserves_independent_policy_and_review_threads(self):
        with patch.object(sys, "path", [str(ROOT), *sys.path]):
            from milli_eval.cli import entry, render_threads, worker_args
            import argparse
            options = dict(number=1, agent="hold", seed=42, frames=24, render_threads=4)
            job = entry("random", options)
            self.assertEqual(job["declared"]["threads"], 4)
            cmd = worker_args("random", options, Path("out"))
            self.assertIn("--render-threads=4", cmd)
            self.assertFalse(any(arg.startswith("--video-threads") for arg in cmd))
            for bad in (0, -1, 65, True, 1.5, "2.0", "max"):
                with self.assertRaises(argparse.ArgumentTypeError):
                    render_threads(bad)


class WorkerAffinity(unittest.TestCase):
    def setUp(self):
        self.allowed = {0, 1, 5, 6, 10, 15}
        self.files = {}
        self.env = {}

        def bind(pid, mask):
            self.assertEqual(pid, 0)
            self.assertTrue(mask and mask <= self.allowed)
            self.allowed = set(mask)

        mocks = [
            patch.object(cpu.os, "sched_getaffinity", create=True,
                         side_effect=lambda pid: set(self.allowed)),
            patch.object(cpu.os, "sched_setaffinity", create=True, side_effect=bind),
            patch.object(cpu.os, "getpid", return_value=0),
            patch.object(cpu.os, "getenv", side_effect=self.env.get),
            patch.object(cpu.platform, "machine", return_value="aarch64"),
            patch.object(cpu, "_read", side_effect=lambda path: self.files.get(path, "")),
        ]
        for mock in mocks:
            mock.start()
            self.addCleanup(mock.stop)

    def topology(self, field, fast, high, low):
        for i in self.allowed:
            self.files[f"/sys/devices/system/cpu/cpu{i}/{field}"] = high if i in fast else low

    def test_spark_prefers_performance_cores_even_for_multiple_threads(self):
        self.allowed = set(range(20))
        fast = {5, 6, 7, 8, 9, 15, 16, 17, 18, 19}
        self.topology("cpu_capacity", fast, "1024", "640")
        self.topology("cpufreq/cpuinfo_max_freq", {0}, "3900000", "2800000")
        for pid in range(20):
            cpu.os.getpid.return_value = pid
            for n in (1, 2, 4, 8, 10, 12):
                self.allowed = set(range(20))
                chosen = cpu.bind_renderer(n)
                self.assertEqual(len(chosen), n)
                self.assertEqual(len(set(chosen) & fast), min(n, 10))
                self.assertEqual(cpu.bind_renderer(n), chosen)

    def test_restricted_cpuset_and_partial_capacity_fall_back_to_frequency(self):
        self.files["/sys/devices/system/cpu/cpu0/cpu_capacity"] = "1024"
        self.topology("cpufreq/cpuinfo_max_freq", {1, 15}, "3900000", "2800000")
        self.assertEqual(cpu.bind_renderer(2), (1, 15))
        self.assertEqual(cpu.bind_renderer(8), (1, 15))

    def test_midr_fallback_with_uniform_capacity(self):
        self.topology("cpu_capacity", set(), "1024", "1024")
        self.topology("regs/identification/midr_el1", {6}, "0x411fd851", "0x410fd870")
        self.assertEqual(cpu.bind_renderer(1), (6,))

    def test_proc_cpuinfo_fallback(self):
        self.files["/proc/cpuinfo"] = "\n\n".join(
            f"processor\t: {i}\nCPU implementer\t: 0x41\nCPU part\t: {part}"
            for i, part in [(10, "0xd85"), (0, "0xd87"), (6, "0xd87")])
        self.allowed = {0, 6, 10}
        self.assertEqual(cpu.bind_renderer(1), (10,))

    def test_incomplete_metadata_uses_original_rotation(self):
        self.topology("cpu_capacity", {6}, "invalid", "600")
        cpu.os.getpid.return_value = 5
        self.assertEqual(cpu.bind_renderer(2), (0, 15))

    def test_legacy_and_x86_auto(self):
        self.topology("cpu_capacity", {6}, "1024", "600")
        for arch, mode, expected in (("arm64", "legacy", 0), ("x86_64", "auto", 0),
                                     ("x86_64", "performance", 6)):
            self.allowed = {0, 6}
            cpu.platform.machine.return_value = arch
            self.env["MILLI_RENDER_AFFINITY"] = mode
            self.assertEqual(cpu.bind_renderer(1), (expected,))

    def test_inherit(self):
        self.env["MILLI_RENDER_AFFINITY"] = "inherit"
        self.assertEqual(cpu.bind_renderer(1), tuple(sorted(self.allowed)))
        cpu.os.sched_setaffinity.assert_not_called()

    def test_explicit_mask(self):
        self.env["MILLI_RENDER_CPUS"] = "5-6, 15"
        self.assertEqual(cpu.bind_renderer(1), (5, 6, 15))
        self.assertEqual(cpu.bind_renderer(1), (5, 6, 15))

    def test_invalid_settings_cannot_expand_affinity(self):
        for spec in ("-1", "1,", "0-5", "6-5", "1-999999999", "a", "2", "1000"):
            self.env["MILLI_RENDER_CPUS"] = spec
            with self.assertRaises(ValueError):
                cpu.bind_renderer(1)
        self.env["MILLI_RENDER_CPUS"] = "1"
        for mode in ("bad", "inherit"):
            self.env["MILLI_RENDER_AFFINITY"] = mode
            with self.assertRaises(ValueError):
                cpu.bind_renderer(1)
        self.env.clear()
        for threads in (0, -1, True, 1.5):
            with self.assertRaises(ValueError):
                cpu.bind_renderer(threads)
        cpu.os.sched_setaffinity.assert_not_called()

    def test_host_without_affinity(self):
        with patch.object(cpu, "os", spec=["getenv"]) as host:
            host.getenv.side_effect = self.env.get
            self.assertEqual(cpu.bind_renderer(1), ())
            self.env["MILLI_RENDER_CPUS"] = "1"
            with self.assertRaises(RuntimeError):
                cpu.bind_renderer(1)


if __name__ == "__main__":
    unittest.main()
