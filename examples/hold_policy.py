"""A minimal policy factory. Repeat the last set point to check the interface."""
import numpy as np


def make(port):
    if port.profile == "rgb" or port.action != "joint":
        raise ValueError("Use proprio, rgb_proprio or state with joint control")

    def act(observation):
        gaps = observation["target_gripper"]
        q = observation["target_q"].reshape(len(gaps), -1)
        action = np.column_stack((q, gaps)).ravel()
        # Return one command, or a 2D sequence with at most port.chunk rows.
        return np.repeat(action[None, :], min(2, port.chunk), axis=0)

    return act


def routed(port):
    """Replace the selector and skill independently when evaluating an agent."""
    from precisionbench import Invoke
    def select(observation):
        return Invoke("wait", "Hold the current joint targets", execute=1)
    return select, {"wait": make(port)}
