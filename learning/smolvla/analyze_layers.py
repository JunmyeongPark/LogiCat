"""Why do some front settings break language? Layer-by-layer comparison of the shared VLM layers 0..15.

For one image + question, runs SmolVLA's front layers under each setting and records the residual
stream entering every layer (hook on input_layernorm) and leaving layer 15 (hook on the final norm).
Compared with the reference setting (original-like, same image format) on the shared token positions:
  cos      mean cosine similarity per token to the reference
  norm     mean residual-stream norm per token
  update   mean ||h_{l+1} - h_l|| / ||h_l||  (how much a layer changes the stream)
Also prints the branch's top-5 next tokens for each setting.

    ~/.venvs/smolvla/bin/python learning/smolvla/analyze_layers.py IMAGE "question" [--format smolvla_special] [--out x.json]
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import torch
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from common import SMOLVLM2_DIR, load_smolvla, tokenizer  # noqa: E402
from probe_formats import SETTINGS  # noqa: E402
from smolvla_branch import FrontConfig, SmolVLABranch, original_inputs  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image", type=Path)
    ap.add_argument("question")
    ap.add_argument("--format", default="smolvla_special", choices=["original", "smolvla_special", "smolvla"])
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()

    from transformers import AutoProcessor
    from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS

    p, keys = load_smolvla(n_cams=1)
    p.eval()
    h, w = p.config.input_features[keys[0]].shape[1:]
    pil = Image.open(a.image).convert("RGB")
    x = torch.from_numpy(np.asarray(pil.resize((w, h)))).permute(2, 0, 1)[None].float().div(255).cuda()
    tok = tokenizer()([f"User: {a.question}<end_of_utterance>\nAssistant:"], return_tensors="pt")
    batch = {
        OBS_LANGUAGE_TOKENS: tok["input_ids"].cuda(),
        OBS_LANGUAGE_ATTENTION_MASK: tok["attention_mask"].bool().cuda(),
        "observation.state": torch.zeros(1, 5, device="cuda"),
        keys[0]: x,
    }
    batch.update(original_inputs(AutoProcessor.from_pretrained(SMOLVLM2_DIR), pil, a.question))

    br = SmolVLABranch(p, SMOLVLM2_DIR)
    text_model = br.vwe.get_vlm_model().text_model
    stream = []
    hooks = [layer.input_layernorm.register_forward_hook(lambda m, i, o: stream.append(i[0].float()))
             for layer in text_model.layers]
    hooks.append(text_model.norm.register_forward_hook(lambda m, i, o: stream.append(i[0].float())))
    # input_layernorm also runs for nothing else in the prefix pass, so `stream` = [h_0 .. h_16]

    runs = {}
    for name, kw in SETTINGS:
        br.front = FrontConfig(image_format=a.format, **kw)
        stream.clear()
        logits = br.logits(batch)[0].float()
        top = torch.topk(logits.softmax(-1), 5)
        runs[name] = {
            "h": [s[0].clone() for s in stream],  # [L, D] per layer
            "top5": [(br.tok.decode([int(i)]), round(float(v), 3)) for v, i in zip(top.values, top.indices)],
        }
    for hk in hooks:
        hk.remove()
    br.remove()

    ref = runs[SETTINGS[0][0]]["h"]
    n = min(r["h"][0].shape[0] for r in runs.values())  # shared positions (state token is appended last)
    res = {"image": str(a.image), "question": a.question, "format": a.format, "tokens_compared": n, "settings": {}}
    for name, r in runs.items():
        hs = [t[:n] for t in r["h"]]
        cos = [float(torch.nn.functional.cosine_similarity(hl, rl[:n], dim=-1).mean()) for hl, rl in zip(hs, ref)]
        norm = [float(hl.norm(dim=-1).mean()) for hl in hs]
        upd = [float(((hs[i + 1] - hs[i]).norm(dim=-1) / hs[i].norm(dim=-1)).mean()) for i in range(len(hs) - 1)]
        res["settings"][name] = {"cos_to_ref": cos, "norm": norm, "update": upd, "top5": r["top5"]}

    layers = [0, 1, 4, 8, 12, 16]
    print(f"format={a.format} tokens={n} (layer index = residual stream entering that layer; 16 = front output)")
    print(f"{'setting':20s} " + " ".join(f"cos@{l:<2d}" for l in layers) + "  | norm@0  norm@16 | mean update | top-1")
    for name, s in res["settings"].items():
        print(f"{name:20s} " + " ".join(f"{s['cos_to_ref'][l]:6.3f}" for l in layers)
              + f"  | {s['norm'][0]:6.1f} {s['norm'][16]:7.1f} | {np.mean(s['update']):11.3f} | {s['top5'][0]}")
    if a.out:
        a.out.write_text(json.dumps(res, indent=1, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
