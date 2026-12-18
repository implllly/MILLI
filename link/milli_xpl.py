"""Optional MILLI policy client for XPolicyLab's synchronous policy API."""
from collections import deque
from contextlib import contextmanager, redirect_stdout
import json
import os
import sys
from urllib.parse import urlsplit
from uuid import uuid4

import numpy as np

try:
    from client_server.ws.model_client import WsModelClient
    from XPolicyLab.utils.action_chunks import validate_action_batch, validate_action_chunk
    from XPolicyLab.utils.process_data import pack_robot_state, unpack_robot_state
except ImportError as exc:
    raise ImportError("Install XPolicyLab in the MILLI environment (see docs/xpolicylab.md)") from exc


def _camera(name, hand):
    # A one-chain AC-One can still see both wrists. Only its active wrist
    # occupies the generic single-arm slot. Never relabel a missing sensor.
    if name in ("wrist", "hand_camera", "wrist_cam", "robotwin_wrist", hand + "_wrist"):
        return "cam_wrist"
    if name in ("head", "left_wrist", "right_wrist"):
        return "cam_" + name
    raise ValueError(f"Unknown MILLI camera {name!r}")


class Policy:
    def __init__(self, port, *, every_step=False):
        if port.profile not in ("rgb", "rgb_proprio", "proprio"):
            raise ValueError("XPolicyLab requires public RGB and/or proprioception")
        if port.action not in ("joint", "pose_base"):
            raise ValueError("XPolicyLab supports absolute joint or pose_base commands")
        self.port = port
        self.every_step = every_step
        self.pending = deque()
        self.batch = os.environ.get("MILLI_XPL_BATCH") == "1"
        self.protocol = os.environ.get("MILLI_XPL_PROTOCOL", "ws")
        if self.protocol not in ("ws", "legacy_tcp"):
            raise ValueError("Expected ws or legacy_tcp")
        self.arms = 2 if port.control_hand == "both" else 1
        width, rest = divmod(len(port.low), self.arms)
        self.action_type = "joint" if port.action == "joint" else "ee"
        if rest or width < 2 or (self.action_type == "ee" and width != 8):
            raise ValueError("Inconsistent MILLI action space")
        self.robot_action_dim_info = dict(arm_dim=[width - 1] * self.arms, ee_dim=[1] * self.arms)
        if os.environ.get("MILLI_XPL_ACTION_TYPE", self.action_type) != self.action_type:
            raise ValueError("MILLI action mode differs from XPolicyLab action_type")
        if "MILLI_XPL_DIMS" in os.environ:
            dims = json.loads(os.environ["MILLI_XPL_DIMS"])
            if dims["ee_dim"] != [1] * self.arms or len(dims["arm_dim"]) != self.arms:
                raise ValueError("XPolicyLab arm or gripper count differs from MILLI control hand")
            if self.action_type == "joint" and dims["arm_dim"] != self.robot_action_dim_info["arm_dim"]:
                raise ValueError("XPolicyLab joint count differs from MILLI")
            self.robot_action_dim_info = dims
        self.cameras = {name: _camera(name, port.control_hand) for name in port.cameras}
        if len(set(self.cameras.values())) != len(self.cameras):
            raise ValueError("Ambiguous wrist camera mapping")
        self.client = None

    def observation(self, obs):
        # Explicit allowlist. No environment, layout, seed, targets or verdict.
        vision = {}
        for name, key in self.cameras.items():
            rgb = obs["images"][name]
            if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[-1] != 3:
                raise ValueError(f"Expected uint8 HWC RGB from {name}")
            vision[key] = {"color": np.ascontiguousarray(rgb)}
            if key == "cam_wrist" and name in ("left_wrist", "right_wrist"):
                # Single-chain AC-One still has a physical three-camera rig.
                # ACT needs the original mount, single-arm policies the alias.
                vision["cam_" + name] = vision[key]
        state = {}
        if self.port.profile != "rgb":
            n = self.arms
            width = 7 if self.action_type == "ee" else self.robot_action_dim_info["arm_dim"][0]
            arm = np.asarray(obs["q" if self.action_type == "joint" else "tcp"])
            gap = np.asarray(obs["gripper"])
            if arm.shape != (n*width,) or gap.shape != (n,):
                raise ValueError("Unexpected measured arm or gripper dimensions")
            arm = arm.reshape(n, width)
            if self.action_type == "ee":
                arm = arm[:, [0, 1, 2, 6, 3, 4, 5]]  # xyzw -> wxyz
            packed = np.column_stack((arm, gap)).ravel()
            if not np.isfinite(packed).all():
                raise ValueError("Non-finite measured state")
            state = unpack_robot_state(packed, self.action_type, self.robot_action_dim_info)
        return dict(instruction=obs["instruction"], vision=vision, state=state,
                    additional_info={"frequency": self.port.hz})

    def actions(self, chunk):
        # Use the same schema validation as upstream deploy.py, including
        # legacy single-arm keys. Validate even the suffix we won't execute.
        validate_action_chunk(chunk, self)
        if not isinstance(chunk, np.ndarray):
            chunk = [pack_robot_state({"state": row}, self.action_type, self.robot_action_dim_info)
                     if isinstance(row, dict) else row for row in chunk]
        commands = np.asarray(chunk, dtype=np.float64)
        if commands.ndim != 2 or commands.shape[1] != len(self.port.low):
            raise ValueError("Wrong action width for this MILLI control hand")
        if self.action_type == "ee":
            blocks = commands.reshape(-1, self.arms, 8)
            norms = np.linalg.norm(blocks[:, :, 3:7], axis=2)
            if np.any(np.abs(norms - 1.) > 1.e-5):
                raise ValueError("Expected a unit wxyz quaternion per arm")
            commands = blocks[:, :, [0, 1, 2, 4, 5, 6, 3, 7]].reshape(commands.shape)
        if (not np.isfinite(commands).all() or (commands < self.port.low).any()
                or (commands > self.port.high).any()):
            raise ValueError("XPolicyLab command outside MILLI limits (angles in rad, gaps in m)")
        return commands[:self.port.chunk]

    def _connect(self):
        self.close()
        # The official client logs connection status to stdout. Reserve
        # stdout for MILLI's machine-readable result.
        with redirect_stdout(sys.stderr):
            url = os.environ.get("MILLI_XPL_URL", "ws://127.0.0.1:19000")
            timeout = float(os.environ.get("MILLI_XPL_TIMEOUT", "120"))
            if self.protocol == "legacy_tcp":
                from client_server.tcp.model_client import ModelClient
                endpoint = urlsplit(url)
                self.client = ModelClient(host=endpoint.hostname, port=endpoint.port, timeout=timeout)
            else:
                self.client = WsModelClient(
                    url=url, evaluation_id=os.environ.get("MILLI_XPL_EVALUATION_ID", "milli"),
                    trial_id=uuid4().hex, request_timeout_s=timeout,
                    max_connect_seconds=float(os.environ.get("MILLI_XPL_CONNECT_TIMEOUT", "30")),
                )

    def reset(self):
        self._connect()
        with redirect_stdout(sys.stderr):
            try:
                self.client.call("reset")
            except BaseException:
                self.close()
                raise

    def act(self, obs):
        if self.client is None:
            raise RuntimeError("Call reset before requesting XPolicyLab actions")
        packet = self.observation(obs)
        # Each MILLI worker owns one simulator. DP and similar single-episode
        # methods delegate to their batch implementation and require this slot.
        packet["env_idx"] = 0
        with redirect_stdout(sys.stderr):
            if self.batch:
                self.client.call("update_obs_batch", obs=[packet])
            else:
                self.client.call("update_obs", obs=packet)
            if not self.pending:
                if self.batch:
                    batch = self.client.call("get_action_batch", obs=[0])
                    validate_action_batch(batch, 1, self)
                    chunk = self.actions(batch[0])
                else:
                    chunk = self.actions(self.client.call("get_action"))
                if not self.every_step:
                    return chunk
                self.pending.extend(chunk)
            return self.pending.popleft()

    def close(self):
        self.pending.clear()
        if self.client is not None:
            client, self.client = self.client, None
            with redirect_stdout(sys.stderr):
                client.close()

    @contextmanager
    def milli_episode(self):
        try:
            yield
            if self.protocol == "ws":
                with redirect_stdout(sys.stderr):
                    self.client.call("trial_end")
        finally:
            self.close()


def make(port):
    """Update observations once per native MILLI action chunk."""
    return Policy(port)


def stream(port):
    """Send every control observation, including intermediate chunk steps."""
    return Policy(port, every_step=True)
