"""Load the checkpoint's own processors and predict a complete ACT chunk."""
import os
import sys

from .wire import output_pipe, receive, send
from .ac_one import VIEWS


def main():
    out = output_pipe()
    import torch
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors

    folder = sys.argv[1]
    device = os.environ.get("MILLI_ACT_DEVICE", "cuda" if torch.cuda.is_available() else "cpu")
    model = ACTPolicy.from_pretrained(folder, local_files_only=True, device=device).to(device).eval()
    pre, post = make_pre_post_processors(
        policy_cfg=model.config, pretrained_path=folder,
        preprocessor_overrides={"device_processor": {"device": device}})
    model.reset()
    with torch.inference_mode():
        while True:
            try:
                obs = receive(sys.stdin.buffer)
            except EOFError:
                break
            batch = {"observation.state": torch.from_numpy(obs["state"])[None]}
            for name in VIEWS:
                key = f"observation.images.{name}"
                rgb = torch.from_numpy(obs[name]).permute(2, 0, 1)
                if tuple(rgb.shape) != tuple(model.config.input_features[key].shape) or rgb.dtype != torch.uint8:
                    raise ValueError(f"Unexpected image for {key}: {rgb.shape} {rgb.dtype}")
                batch[key] = rgb[None].float() / 255
            actions = post(model.predict_action_chunk(pre(batch)))
            send(out, actions=actions[0].cpu().numpy())


if __name__ == "__main__":
    main()
