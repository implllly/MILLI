"""Test doubles only. No MILLI imports and no access to the reference answers."""

import hashlib
import json
import os
import time
import numpy as np


def fingerprint(obs):
    def visit(v):
        if isinstance(v, dict):
            return {k: visit(x) for k, x in v.items()}
        if isinstance(v, np.ndarray):
            if v.flags.writeable:
                raise ValueError('writable observation')
            return hashlib.sha256(str((v.shape, v.dtype.str)).encode() + v.tobytes()).hexdigest()
        return v

    return hashlib.sha256(json.dumps(visit(obs), sort_keys=True, allow_nan=False).encode()).hexdigest()


def make(port, settings):
    if os.getenv('MILLI_POLICY_CONFIG') or os.getenv('MILLI_ROOT') or os.getenv('PYTHONPATH'):
        raise ValueError('host context exposed')
    mode = settings['mode']
    if mode == 'exit':
        os._exit(31)
    if mode == 'slow_start':
        time.sleep(30)

    class Probe:
        resets = 0

        def reset(self):
            self.resets += 1

        def act(self, obs):
            out = np.asarray(port['low'], float)
            if mode == 'crash':
                os._exit(32)
            if mode == 'timeout':
                time.sleep(30)
            if mode == 'nan':
                return out * np.nan
            if mode == 'over':
                return np.asarray(port['high']) + 0.01
            if mode == 'short':
                return out[:-1]
            if mode == 'oversize':
                return np.tile(out, (port['chunk'] + 1, 1))
            if mode == 'nested' or 'subtask' not in obs:
                return dict(
                    skill='missing' if mode == 'unknown' else 'audit',
                    instruction=str(self.resets) + '/' + fingerprint(obs),
                    execute=2 if mode in ('chunk', 'toofew') else 1,
                )
            if mode == 'chunk':
                return np.tile(np.r_[obs['target_q'], obs['target_gripper']], (3, 1))
            return out

    probe = Probe()
    return probe, {'audit': probe}
