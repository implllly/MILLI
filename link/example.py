"""PiPER USB-C communication check. Holds commanded positions. No task policy."""

import numpy as np


def make(port, settings):
    if (port['arm'], port['action'], port['profile'], len(port['low'])) != (
        'piper',
        'joint',
        'rgb_proprio',
        7,
    ):
        raise ValueError('this example requires the PiPER USB-C joint interface')

    def hold(observation):
        return np.r_[observation['target_q'], observation['target_gripper']]

    if settings.get('dispatch'):

        def router(observation):
            return {'skill': 'hold', 'instruction': 'Maintain the current joint targets.', 'execute': 1}

        return router, {'hold': hold}
    return hold
