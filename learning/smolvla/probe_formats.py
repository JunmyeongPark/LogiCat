"""Qualitative probe: branch output for every image format x front setting on one image.

Not an accuracy measurement (that is step 4, on recycling images). Greedy decoding.

    ~/.venvs/smolvla/bin/python learning/smolvla/probe_formats.py IMAGE "question" --out result.json
"""
import argparse
import json
import sys
from pathlib import Path

import torch
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from common import SMOLVLM2_DIR, load_smolvla, tokenizer  # noqa: E402
from smolvla_branch import FrontConfig, SmolVLABranch, original_inputs  # noqa: E402

SETTINGS = [  # cumulative changes from the original towards SmolVLA
    ("orig", dict(front_rope_base=100_000, embed_scale=False, attention="causal", use_state=False)),
    ("rope10k", dict(front_rope_base=10_000, embed_scale=False, attention="causal", use_state=False)),
    ("+scale", dict(front_rope_base=10_000, embed_scale=True, attention="causal", use_state=False)),
    ("+smolvla_attn", dict(front_rope_base=10_000, embed_scale=True, attention="smolvla", use_state=False)),
    ("+state", dict(front_rope_base=10_000, embed_scale=True, attention="smolvla", use_state=True)),
    # without the sqrt(hidden) scale, to see attention / state on their own
    ("rope10k+attn", dict(front_rope_base=10_000, embed_scale=False, attention="smolvla", use_state=False)),
    ("rope10k+attn+state", dict(front_rope_base=10_000, embed_scale=False, attention="smolvla", use_state=True)),
]
FORMATS = ["original", "smolvla_special", "smolvla"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image", type=Path)
    ap.add_argument("question")
    ap.add_argument("--max-new-tokens", type=int, default=24)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()

    from transformers import AutoProcessor
    from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS

    p, keys = load_smolvla(n_cams=1)
    p.eval()
    h, w = p.config.input_features[keys[0]].shape[1:]
    pil = Image.open(a.image).convert("RGB")
    x = torch.from_numpy(__import__("numpy").asarray(pil.resize((w, h)))).permute(2, 0, 1)[None].float().div(255).cuda()
    prompt = f"User: {a.question}<end_of_utterance>\nAssistant:"
    tok = tokenizer()([prompt], return_tensors="pt")
    batch = {
        OBS_LANGUAGE_TOKENS: tok["input_ids"].cuda(),
        OBS_LANGUAGE_ATTENTION_MASK: tok["attention_mask"].bool().cuda(),
        "observation.state": torch.zeros(1, 5, device="cuda"),
        keys[0]: x,
    }
    batch.update(original_inputs(AutoProcessor.from_pretrained(SMOLVLM2_DIR), pil, a.question))

    br = SmolVLABranch(p, SMOLVLM2_DIR)
    res = {"image": str(a.image), "question": a.question, "outputs": {}}
    for fmt in FORMATS:
        for name, kw in SETTINGS:
            br.front = FrontConfig(image_format=fmt, **kw)
            txt = br.generate(batch, a.max_new_tokens)[0]
            res["outputs"][f"{fmt}/{name}"] = txt
            print(f"{fmt:16s} {name:14s} {txt!r}", flush=True)
    br.remove()
    if a.out:
        a.out.write_text(json.dumps(res, indent=1, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
