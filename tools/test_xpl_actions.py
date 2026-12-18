"""CPU integration test. MILLI_XPL_DEMOS=<benchmark root> bash milli python tools/test_xpl_actions.py"""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np


@unittest.skipUnless(os.environ.get("MILLI_XPL_DEMOS"), "requires the accepted MILLI benchmark")
class ActionExports(unittest.TestCase):
    def test_real_episodes(self):
        import h5py
        from xpl_convert import export, get_robot_action_dim_info
        from check_xpl_data import verify
        from XPolicyLab.policy.ACT.detr import process_data as act

        benchmark = Path(os.environ["MILLI_XPL_DEMOS"]).resolve(strict=True)
        for single in (True, False):
            cfg = "milli_single6" if single else "milli_dual6"
            task = "m3-insert" if single else "lens"
            src = benchmark if single else benchmark / "everyday"
            dims = get_robot_action_dim_info(cfg)
            with self.subTest(task=task), TemporaryDirectory() as tmp:
                with self.assertRaises(ValueError):
                    export(src, task, 1, Path(tmp), cfg, hand="left")
                pairs = {}
                for kind, width in (("joint", 7), ("ee", 8)):
                    raw = Path(tmp)/kind
                    processed = raw/"processed"
                    manifest = export(src, task, 1, raw, cfg, kind)
                    with self.assertRaises(ValueError):
                        export(src, task, 1, raw, cfg, "ee" if kind == "joint" else "joint")
                    # Exercise the official processor without changing its shared TASK_CONFIGS.
                    act.action_type = kind
                    act.data_transform(raw/"data", 1, raw, processed, dims)
                    check = verify(raw, processed, src, task)
                    self.assertEqual(check["action_dim"], width * (1 if single else 2))
                    self.assertEqual(check["rgb_frames_compared"], 9)
                    with h5py.File(processed/"episode_0.hdf5") as data:
                        pairs[kind] = (data["observations/qpos"][:], data["action"][:])
                seed = manifest["episodes"][0]["seed"]
                self.check_native(src, seed, single, pairs["joint"], pairs["ee"])

    def check_native(self, src, seed, single, joint, ee):
        import mujoco as mj
        from milli_sim import environment

        if single:
            with np.load(src/"industrial/m3/04/raw"/str(seed)/"trace.npz") as trace:
                motors = trace["motor"]
                starts = np.arange(0, len(motors), 100)
                measured = trace["qpos_1khz"][starts]
                commands = motors[np.minimum(starts+99, len(motors)-1)]
                for expected, actual in zip((measured, commands), joint):
                    q_gap = np.c_[expected[:, :6], expected[:, 6]+expected[:, 7]]
                    np.testing.assert_array_equal(actual, q_gap.astype("f"))
        else:
            with np.load(src/"lens/raw"/str(seed)/"frames30.npz") as trace:
                commands = trace["native_action"]
                index = np.minimum(np.arange(0, len(commands), 5)+4, len(commands)-1)
                np.testing.assert_array_equal(joint[0], trace["state"][::3].astype("f"))
                np.testing.assert_array_equal(joint[1], commands[index].astype("f"))
                recorded = trace["tcp"][::3].reshape(-1, 2, 7)
                wxyz = recorded[:, :, [0, 1, 2, 6, 3, 4, 5]]
                np.testing.assert_array_equal(ee[0].reshape(-1, 2, 8)[:, :, :7], wxyz.astype("f"))

        opts = dict(hand="right", posture="ready") if single else {}
        key = 4 if single else "life/lens"
        with environment(key, arm="ac", observation="proprio", command="pose_base", hz=10,
                         **opts) as (_, env):
            env.reset(seed=seed)
            if single:
                servo = env.native.servo
                model = servo.model
            else:
                from milli_living.env import vector_obs
                model = env.m
            data = mj.MjData(model)
            # Read poses back via public sensing on a scratch state, including the final target.
            for packed, poses in zip(joint, ee):
                np.testing.assert_array_equal(packed[:, 6::7], poses[:, 7::8])
                for i in (0, len(packed)//2, -1):
                    if single:
                        data.qpos[servo.arm] = packed[i, :6]
                        obs = servo.sense(data)
                    else:
                        for arm, row in zip(env.arms, packed[i].reshape(2, 7)):
                            data.qpos[arm.qpos[:-2]] = row[:6]
                        mj.mj_forward(model, data)
                        obs = vector_obs(env.arms, data)
                    xyzw = obs["tcp"].reshape(-1, 7)
                    got = poses[i].reshape(-1, 8)
                    np.testing.assert_allclose(got[:, :3], xyzw[:, :3], atol=1e-6, rtol=0)
                    dot = (got[:, 3:7] * xyzw[:, [6, 3, 4, 5]]).sum(axis=1)
                    np.testing.assert_allclose(abs(dot), 1., atol=1e-6, rtol=0)


if __name__ == "__main__":
    unittest.main()
