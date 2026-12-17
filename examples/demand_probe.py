"""Image-dependent diagnostic for AC-One. No scene state enters the policy."""
import hashlib
import json
import os
from pathlib import Path

import numpy as np


def make(port):
    if (port.arm, port.action, port.profile, port.hz) != ('ac', 'joint', 'rgb_proprio', 20):
        raise ValueError('Use AC-One RGB + proprioception with joint control at 20 Hz')
    if len(port.low) != 7 or set(port.cameras) != {'head', 'left_wrist', 'right_wrist'}:
        raise ValueError('Expected three cameras and a single active arm')
    log = Path(os.environ['MILLI_PROBE_LOG']) if os.environ.get('MILLI_PROBE_LOG') else None
    interval = int(os.environ.get('MILLI_PROBE_INTERVAL', 0))
    if log:
        log.touch(exist_ok=False)
    tick = 0
    offset = 0.0
    initial = None

    def act(obs):
        nonlocal tick, offset, initial
        now = float(obs['time_s'][0])
        stamp = float(obs['exposure_s'][0])
        action = np.concatenate((obs['target_q'], obs['target_gripper']))
        if initial is None:
            initial = float(action[0])
        phase = tick % 24
        images = {}
        # With stride 4, ticks 5 and 7 both consume the exposure from tick 4.
        # Ticks 14 and 15 wait for the next scheduled observation. Leave the
        # last three ticks of each cycle idle, without shortening the episode.
        read = tick % interval == 0 if interval else phase in (0, 5, 7, 16)
        if read:
            for name in port.cameras:
                image = obs['images'][name]
                if image.flags.writeable or not np.array_equal(image, obs['images'][name]):
                    raise ValueError('Expected stable, read-only pixels on repeated access')
                images[name] = hashlib.sha256(image.tobytes()).hexdigest()
            offset = (0.001 + int(images['head'][:2], 16) / 255000) * (1 if phase < 7 else -1)
        idle = phase in (14, 15) or phase >= 21
        if not idle:
            action[0] = np.clip(initial + offset, port.low[0], port.high[0])
        if log:
            row = dict(tick=tick, now_s=now, exposure_s=stamp, image_age_s=now-stamp,
                       q_sha256=hashlib.sha256(obs['q'].tobytes()).hexdigest(),
                       images=images, idle=idle, command=action.tolist())
            with log.open('a', encoding='utf-8') as f:
                f.write(json.dumps(row, allow_nan=False)+'\n')
        tick += 1
        return action
    return act
