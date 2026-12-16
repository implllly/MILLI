"""Diagnostic for a left-arm model trained on head and left-wrist images.

    bash milli run base/01-ac-n08 runs/left --hand left --agent ac_one:make \
        --plugins examples --observation rgb_proprio --frames 2 --record

The simulator still records all three sensors. Replace the hold command with
inference after checking the model's units, normalization, action order and rate.
"""
import numpy as np


def make(port):
    if (port.arm, port.control_hand, port.action, port.profile) != (
            'ac', 'left', 'joint', 'rgb_proprio'):
        raise ValueError('This example requires left-arm AC-One RGB + proprioception')
    if not {'head', 'left_wrist'}.issubset(port.cameras):
        raise ValueError('Expected the head and left wrist')
    if len(port.low) != 7 or port.calibration.joints[0] != 'left_j1':
        raise ValueError('Expected six left-arm joints and one gripper command')

    def act(obs):
        # A model may consume any named subset. Never map a missing wrist to
        # the other side or infer the command destination from image order.
        images = obs['images']
        model_input = dict(head=images['head'], left_wrist=images['left_wrist'],
                           q=obs['q'], gripper=obs['gripper'])
        if model_input['head'].shape != model_input['left_wrist'].shape:
            raise ValueError('This example expects matching camera sizes')
        # Diagnostic only. Keep the current targets during the capture.
        return np.concatenate((obs['target_q'], obs['target_gripper']))

    # Formal evaluations log precisely the two views crossing this boundary.
    act.milli_cameras = lambda tick, available: ('head', 'left_wrist')
    return act
