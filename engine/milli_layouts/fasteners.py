"""Place the feeder, M3 workpiece and key rack. Keep loaded joints intact."""
from dataclasses import replace

import gymnasium as gym
import mujoco as mj
import numpy as np

from precisionbench.fasten import FROZEN, M3, TASK

from .sampling import Infeasible, check_head, pose, vec


def build(task, draw, settings):
    mode = next(name for name, identifier in TASK.items() if identifier == task.task)
    env = Bench(task.protocol(settings), mode=mode)
    try:
        summary = env.arrange(draw)
    except Exception:
        env.close()
        raise
    return env, summary


class Bench(M3):
    def arrange(self, draw):
        from free228 import CENTER, LEG, Hand
        from fastener.pocket import design

        if self.conditional:
            case = FROZEN[draw.seed % len(FROZEN)]
            if case != self.case_id:
                self._compile(case)
        m = self.a.m
        r = draw.rng()
        # Keep the plate at the original location for a loaded thread.
        plate = (m.body("fixture").pos.copy() if self.conditional else
                 r.uniform([.371, -.157, .04], [.459, -.060, .04]))
        feed = r.uniform([.346, -.062, .04], [.456, .055, .04])
        rack = r.uniform([.271, -.123, .04], [.357, .050, .04])
        grip = rack + [CENTER, 0, LEG]
        if (np.linalg.norm(feed - plate) < .058 or
                min(np.linalg.norm(grip[:2] - p[:2]) for p in (feed, plate)) < .061):
            raise Infeasible("rack_spacing")
        check_head(plate * 1000, feed * 1000, grip * 1000)
        hand = Hand(m)
        try:
            for x in (feed + [0, 0, .0022], plate + [0, 0, .0142], grip):
                for z in (0., .026):
                    hand.pose(x + [0, 0, z], .016)
        except (ValueError, ArithmeticError) as exc:
            raise Infeasible("key_reach") from exc
        self.bench = replace(design(draw.seed, "fixture"), plate=tuple(plate), feed=tuple(feed))
        self.rack = rack
        return pose(feed * 1000, plate * 1000, 0, rack_mm=vec(rack * 1000),
                    checkpoint=self.case_id if self.conditional else None)

    def reset(self, *, seed=None, options=None):
        """Use the original actuators, contact witness, control and grading.

        The feed track cannot run a prefix. The two conditional tracks may
        only change the positions of the now-empty return pockets.
        """
        from fastener.baseline import archive
        from fastener.sensing import load
        from free228 import Hand

        gym.Env.reset(self, seed=seed)
        if options:
            raise ValueError("reset overrides disabled")
        self.close()
        self.last = None
        self.cursor = self.presteps = self.idx = 0
        self.fault = ""
        m, d = self.a.m, self.a.d
        if self.conditional:
            x, _, _ = archive(self.case_id, self.mode)
            mj.mj_resetData(m, d)
            load(d, x)
            m.body("feed").pos[:] = self.bench.feed
            m.body("key_holder").pos[:] = self.rack
            self.start_name = f"checkpoint-{self.case_id:03}"
        else:
            # Set the free parts directly at their final stock positions.
            # An intermediate key at the old depot could intersect a new feeder.
            c = self.bench
            mj.mj_resetData(m, d)
            m.body("fixture").pos[:] = c.plate
            m.body("feed").pos[:] = c.feed
            m.body("key_holder").pos[:] = self.rack
            hand = Hand(m)
            m.geom_friction[hand.pad_ids, 0] = c.pad
            d.qpos[8:11] = np.asarray(c.feed) + [0., 0., .002235]
            d.qpos[11:15] = [1., 0., 0., 0.]
            d.qpos[15:18] = self.rack + [0., 0., .00008]
            d.qpos[18:22] = [1., 0., 0., 0.]
            hand.reset(d, np.asarray(c.feed) + [0., 0., .0242], .016)
            self.start_name = "stock"
        self.witness.reset(d)
        if self.conditional:
            empty = [m.body(k).id for k in ("feed", "key_holder")]
            if np.isin(m.geom_bodyid[d.contact.geom], empty).any():
                raise Infeasible("empty_rack_contact")
        self.block = round(.001 / m.opt.timestep)
        self.raw = np.empty((self.servo.period * self.protocol.horizon, self.witness.width))
        self.clock0 = d.time
        self.start_relative = ((d.qpos[8:11] - m.body("fixture").pos) * 1000).tolist()
        self.ended = False
        return self._observe(), {}
