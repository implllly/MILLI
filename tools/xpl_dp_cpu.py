"""Serve DP on CPU using upstream XPolicyLab's model, runner and WebSocket transport."""
import asyncio
from pathlib import Path

import dill
import hydra
import torch

from client_server.ws.model_server import PolicyServer, PolicyServerConfig
from XPolicyLab.policy.DP import model as dp
from XPolicyLab.setup_policy_server import parse_args_and_config
from XPolicyLab.utils.checkpoint_resolver import resolve_checkpoint_root


class CpuDP(dp.Model):
    """Load the same workspace and EMA weights without the adapter's fixed cuda:0."""

    def get_model(self, model_cfg):
        policy_dir = Path(dp.__file__).resolve().parent
        root = resolve_checkpoint_root(model_cfg, policy_dir / "checkpoints", policy_dir=policy_dir)
        checkpoint = self._resolve_checkpoint_file(root, model_cfg.get("checkpoint_num", "latest"))
        payload = torch.load(checkpoint, map_location="cpu", pickle_module=dill)
        cfg = payload["cfg"]
        workspace = hydra.utils.get_class(cfg._target_)(cfg, output_dir=None)
        workspace.load_payload(payload, exclude_keys=("optimizer",))
        policy = workspace.ema_model if cfg.training.use_ema else workspace.model
        print(f"DP loaded on CPU from {checkpoint}", flush=True)
        return policy.cpu().eval()


if __name__ == "__main__":
    config = parse_args_and_config()
    if config["policy_name"] != "DP" or config["protocol"] != "ws":
        raise ValueError("CPU server requires XPolicyLab DP over WebSocket")
    server = PolicyServer(CpuDP(config), PolicyServerConfig(
        host=config["host"], port=int(config["port"]),
        ws_ping_interval_s=config.get("ws_ping_interval_s", 20.0),
        ws_ping_timeout_s=config.get("ws_ping_timeout_s", 20.0)))
    try:
        asyncio.run(server.serve_forever())
    except KeyboardInterrupt:
        pass
