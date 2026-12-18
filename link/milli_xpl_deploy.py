"""Drive an installed XPolicyLab deploy.py, one public MILLI control tick at a time.

The deployment loop runs trusted local code. The simulation stays on the main
thread. A call to take_action blocks until MILLI supplies the next observation
or closes the episode. No robot, geometry, seed or scoring object is supplied.
"""
from contextlib import contextmanager, redirect_stdout
from importlib import import_module
import os
from queue import Empty, SimpleQueue
import sys
from threading import Thread

from milli_eval.common import ROOT, require, token

# Resolve policy modules from the source checkout, not the client-only wheel.
sys.path.insert(0, str(ROOT.parent))
from milli_xpl import Policy


class Task:
    num_envs = 1

    def __init__(self, bridge, incoming, outgoing):
        self.action_type = bridge.action_type
        self.robot_action_dim_info = bridge.robot_action_dim_info
        self.task_name = bridge.port.task.removeprefix("life/")
        self.run_id = os.environ.get("MILLI_XPL_EVALUATION_ID", "milli")
        self.episode_step_limit = bridge.port.horizon
        self.episode_step = 0
        self._receive, self._send = incoming.get, outgoing.put
        self._obs = self._receive()

    def is_episode_end(self):
        return self._obs is None

    def get_obs(self):
        require(not self.is_episode_end(), "observation requested after episode end")
        return self._obs

    def take_action(self, action):
        require(not self.is_episode_end(), "command after episode end")
        self._send(("action", action))
        self.episode_step += 1
        self._obs = self._receive()

    def get_running_env_idx_list(self):
        return [] if self.is_episode_end() else [0]

    def get_obs_batch(self, env_idx_list):
        require(list(env_idx_list) == [0], "MILLI has one environment slot")
        return [self.get_obs()]

    def take_action_batch(self, actions, env_idx_list):
        require(list(env_idx_list) == [0] and len(actions) == 1, "expected one active environment")
        self.take_action(actions[0])


class Client:
    """Track the terminal RPC, which some deployment loops send themselves."""
    def __init__(self, client):
        self.client = client
        self.ended = False

    def call(self, func_name=None, obs=None, **kwargs):
        if func_name == "trial_end":
            require(not self.ended, "duplicate trial_end")
            self.ended = True
        return self.client.call(func_name, obs=obs, **kwargs)


class Deployment(Policy):
    worker = None

    def reset(self):
        require(self.worker is None, "deployment loop already running")
        name = token(os.environ["MILLI_XPL_DEPLOY_POLICY"])
        method = "eval_one_episode_batch" if self.batch else "eval_one_episode"
        with redirect_stdout(sys.stderr):
            module = import_module(f"XPolicyLab.policy.{name}.deploy")
            self.evaluate = getattr(module, method)
        self._connect()  # deploy.py owns reset, including policy-specific reset RPCs.
        self.rpc = Client(self.client)
        self.incoming, self.outgoing = SimpleQueue(), SimpleQueue()
        self.worker = Thread(target=self._run, daemon=True, name="xpl-deploy")
        self.worker.start()

    def _run(self):
        try:
            task = Task(self, self.incoming, self.outgoing)
            if not task.is_episode_end():
                self.evaluate(task, self.rpc)
            self.outgoing.put(("done", None))
        except BaseException as exc:
            self.outgoing.put(("error", exc))

    def _exchange(self, obs, expected):
        self.incoming.put(obs)
        try:
            kind, value = self.outgoing.get(timeout=float(os.environ.get("MILLI_XPL_TIMEOUT", "120")))
        except Empty as exc:
            raise TimeoutError("XPolicyLab deploy loop did not respond") from exc
        if kind == "error":
            raise RuntimeError("XPolicyLab deploy loop failed") from value
        require(kind == expected, f"unexpected deployment result {kind}, expected {expected}")
        return value

    def act(self, obs):
        require(self.worker is not None, "reset before deployment")
        packet = self.observation(obs)
        packet["env_idx"] = 0
        action = self._exchange(packet, "action")
        return self.actions([action])[0]

    @contextmanager
    def milli_episode(self):
        # Preserve the runner's JSON stdout even if the third-party loop prints.
        with redirect_stdout(sys.stderr):
            try:
                yield
                self._exchange(None, "done")
                if self.protocol == "ws" and not self.rpc.ended:
                    self.rpc.call("trial_end")
            finally:
                if self.worker is not None:
                    if self.worker.is_alive():
                        self.incoming.put(None)
                    self.worker.join(timeout=1)
                self.close()
                self.worker = None


def make(port):
    return Deployment(port)
