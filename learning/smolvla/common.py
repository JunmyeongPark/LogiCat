"""Shared helpers for SmolVLA experiments (LeRobot venv: ~/.venvs/smolvla).

Checkpoints live in a local cache so nothing is re-downloaded:
  ~/.cache/logicat/ckpt/smolvla_base                 (lerobot/smolvla_base @ 5e8d12a)
  ~/.cache/logicat/ckpt/smolvlm2_500m_video_instruct (HuggingFaceTB/SmolVLM2-500M-Video-Instruct @ 4cde9d2)
"""
from pathlib import Path

import torch

CKPT = Path.home() / ".cache/logicat/ckpt"
SMOLVLA_DIR = CKPT / "smolvla_base"
SMOLVLM2_DIR = CKPT / "smolvlm2_500m_video_instruct"

ARM_DIM = 5  # joint1..4, gripper (learning/actions.py), base excluded
WRIST_KEY = "observation.images.wrist"


def load_smolvla(device="cuda", n_cams=1, image_hw=(480, 640)):
    """Load smolvla_base configured for our arm: 5-dim state/action, `n_cams` cameras."""
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.configs.types import FeatureType, PolicyFeature
    from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

    cfg = PreTrainedConfig.from_pretrained(SMOLVLA_DIR)
    cfg.vlm_model_name = str(SMOLVLM2_DIR)  # local tokenizer/config, no download
    cfg.load_vlm_weights = False  # weights come from the smolvla checkpoint
    cfg.device = device
    feats = {"observation.state": PolicyFeature(type=FeatureType.STATE, shape=(ARM_DIM,))}
    keys = [WRIST_KEY] + [f"observation.images.extra{i}" for i in range(1, n_cams)]
    for k in keys:
        feats[k] = PolicyFeature(type=FeatureType.VISUAL, shape=(3, *image_hw))
    cfg.input_features = feats
    cfg.output_features = {"action": PolicyFeature(type=FeatureType.ACTION, shape=(ARM_DIM,))}
    policy = SmolVLAPolicy.from_pretrained(SMOLVLA_DIR, config=cfg)
    return policy.to(device), keys


def tokenizer():
    from transformers import AutoTokenizer

    return AutoTokenizer.from_pretrained(SMOLVLM2_DIR)


def dummy_batch(policy, keys, batch_size, task="pick the can and place it in the can bin", with_action=False):
    """Random observation batch in the post-preprocessor format (normalized, tokenized)."""
    from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS

    cfg = policy.config
    dev = cfg.device
    tok = tokenizer()(
        [task + "\n"] * batch_size,
        padding="max_length",
        padding_side="right",
        max_length=cfg.tokenizer_max_length,
        truncation=True,
        return_tensors="pt",
    )
    b = {
        OBS_LANGUAGE_TOKENS: tok["input_ids"].to(dev),
        OBS_LANGUAGE_ATTENTION_MASK: tok["attention_mask"].bool().to(dev),
        "observation.state": torch.randn(batch_size, ARM_DIM, device=dev),
    }
    for k in keys:
        b[k] = torch.rand(batch_size, *cfg.input_features[k].shape, device=dev)
    if with_action:
        b["action"] = torch.randn(batch_size, cfg.chunk_size, ARM_DIM, device=dev)
        b["action_is_pad"] = torch.zeros(batch_size, cfg.chunk_size, dtype=torch.bool, device=dev)
    return b
