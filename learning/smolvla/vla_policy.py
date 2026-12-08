"""Load a fine-tuned SmolVLA approach policy (learning/smolvla/train.sh output) and get action chunks.

The policy was trained on joints 1-4 of the follower arm (encoder values, no sag correction), wrist D435 colour at
10 fps, image key renamed wrist -> camera1 (train.sh --rename_map). One action = absolute joint1..4 target for the
next 0.1 s step.

    from vla_policy import VLAPolicy
    pol = VLAPolicy("~/vla_dataset/runs/real_v1_1206_2338")      # run dir, checkpoint dir or pretrained_model dir
    chunk = pol.chunk(rgb_hwc_uint8, state4, "approach the can")  # (n, 4) numpy, rad
"""
from __future__ import annotations

import time
from pathlib import Path

import numpy as np
import torch

CKPT = Path.home() / ".cache/logicat/ckpt"
SMOLVLM2_DIR = CKPT / "smolvlm2_500m_video_instruct"
CAMERA_KEY = "observation.images.camera1"
WRIST_KEY = "observation.images.wrist"


def pretrained_dir(path) -> Path:
    """Accepts a training output dir (uses checkpoints/last), a checkpoints/NNNNNN dir or a pretrained_model dir."""
    p = Path(path).expanduser()
    for cand in (p, p / "pretrained_model", p / "checkpoints" / "last" / "pretrained_model"):
        if (cand / "config.json").exists() and (cand / "model.safetensors").exists():
            return cand
    raise FileNotFoundError(f"no pretrained_model under {p}")


class VLAPolicy:
    def __init__(self, path, device="cuda"):
        from lerobot.configs.policies import PreTrainedConfig
        from lerobot.policies.factory import make_pre_post_processors
        from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

        self.dir = pretrained_dir(path)
        cfg = PreTrainedConfig.from_pretrained(self.dir)
        cfg.device = device
        cfg.vlm_model_name = str(SMOLVLM2_DIR)  # local tokenizer, no download
        cfg.load_vlm_weights = False            # all weights come from the checkpoint
        self.cfg = cfg
        self.device = device
        self.policy = SmolVLAPolicy.from_pretrained(self.dir, config=cfg).to(device).eval()
        self.pre, self.post = make_pre_post_processors(cfg, pretrained_path=str(self.dir))
        self.image_key = CAMERA_KEY if CAMERA_KEY in cfg.input_features else next(
            k for k in cfg.input_features if k.startswith("observation.images."))
        self.last_ms = 0.0

    @torch.no_grad()
    def chunk(self, rgb, state, task) -> np.ndarray:
        """rgb: HxWx3 uint8 (RGB, 480x640 like the recordings); state: joint1..4 rad. Returns (chunk, 4) rad."""
        t0 = time.perf_counter()
        img = torch.from_numpy(np.ascontiguousarray(rgb)).permute(2, 0, 1).float().div(255.0)
        obs = {self.image_key: img.unsqueeze(0).to(self.device),
               "observation.state": torch.as_tensor(np.asarray(state, np.float32)[:4]).unsqueeze(0).to(self.device),
               "task": [task]}
        batch = self.pre(obs)
        if self.image_key not in batch and WRIST_KEY in batch:  # in case a rename step is part of the pipeline
            batch[self.image_key] = batch.pop(WRIST_KEY)
        actions = self.policy.predict_action_chunk(batch)          # (1, n, 4) normalized
        actions = self.post(actions)                               # unnormalized
        if isinstance(actions, dict):
            actions = actions["action"]
        out = actions[0].float().cpu().numpy()
        self.last_ms = (time.perf_counter() - t0) * 1000
        return out[:, :4]
