"""Weight-shared language path (A3) vs. a separately loaded SmolVLM2, next to SmolVLA.

Measures, on this GPU:
  - added VRAM of each language path on top of SmolVLA (allocator view, weights only and peak per call)
  - language latency (greedy, up to --max-new-tokens) and SmolVLA action-chunk latency
  - generated text for each image: A3 (64-token image + special tokens), A3 with the original image
    format, the separate model, and D (SmolVLA computation as is) for contrast

    ~/.venvs/smolvla/bin/python learning/smolvla/bench_weight_shared.py IMG [IMG ...] --question "..." --out x.json

Note: the separate model uses transformers generate() with a KV cache; the weight-shared path recomputes
the whole sequence per token (no KV cache), so its latency is an upper bound.
"""
import argparse
import json
import statistics
import sys
import time
from pathlib import Path

import numpy as np
import torch
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from common import SMOLVLM2_DIR, dummy_batch, load_smolvla, tokenizer  # noqa: E402
from smolvla_branch import SMOLVLA_D, FrontConfig, SmolVLABranch, original_inputs  # noqa: E402

GB = 1024**3
A3 = FrontConfig(front_rope_base=10_000, embed_scale=False, attention="causal", use_state=False, image_format="smolvla_special")
A3_ORIG = FrontConfig(front_rope_base=10_000, embed_scale=False, attention="causal", use_state=False, image_format="original")


def sync_time(fn, n):
    ts, out = [], None
    for _ in range(n):
        torch.cuda.synchronize()
        t = time.perf_counter()
        out = fn()
        torch.cuda.synchronize()
        ts.append(time.perf_counter() - t)
    return out, 1000 * statistics.median(ts)


def mem():
    torch.cuda.synchronize()
    return torch.cuda.memory_allocated() / GB


def peak(fn):
    torch.cuda.synchronize()
    torch.cuda.reset_peak_memory_stats()
    out = fn()
    torch.cuda.synchronize()
    return out, torch.cuda.max_memory_allocated() / GB


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("images", nargs="+", type=Path)
    ap.add_argument("--question", default="Describe this image in one sentence.")
    ap.add_argument("--max-new-tokens", type=int, default=24)
    ap.add_argument("--repeat", type=int, default=3)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()

    from transformers import AutoModelForImageTextToText, AutoProcessor
    from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS

    proc = AutoProcessor.from_pretrained(SMOLVLM2_DIR)
    res = {"question": a.question, "max_new_tokens": a.max_new_tokens, "gpu": torch.cuda.get_device_name()}

    base = mem()
    p, keys = load_smolvla(n_cams=1)
    p.eval()
    res["smolvla_weights_gb"] = mem() - base
    act_batch = dummy_batch(p, keys, 1)
    _, res["action_chunk_ms_smolvla_only"] = sync_time(lambda: p.predict_action_chunk(dict(act_batch)), a.repeat + 2)

    before = mem()
    br = SmolVLABranch(p, SMOLVLM2_DIR, A3)
    res["weight_shared_added_gb"] = mem() - before
    _, res["action_chunk_ms_with_weight_shared"] = sync_time(lambda: p.predict_action_chunk(dict(act_batch)), a.repeat + 2)

    h, w = p.config.input_features[keys[0]].shape[1:]
    tok = tokenizer()([f"User: {a.question}<end_of_utterance>\nAssistant:"], return_tensors="pt")

    def batch_for(pil):
        x = torch.from_numpy(np.asarray(pil.resize((w, h)))).permute(2, 0, 1)[None].float().div(255).cuda()
        b = {OBS_LANGUAGE_TOKENS: tok["input_ids"].cuda(), OBS_LANGUAGE_ATTENTION_MASK: tok["attention_mask"].bool().cuda(),
             "observation.state": torch.zeros(1, 5, device="cuda"), keys[0]: x}
        b.update(original_inputs(proc, pil, a.question))
        return b

    images = [(img, Image.open(img).convert("RGB")) for img in a.images]
    rows = []
    for img, pil in images:
        b = batch_for(pil)
        row = {"image": str(img)}
        for name, fc in [("weight_shared_A3", A3), ("weight_shared_A3_origfmt", A3_ORIG), ("D_smolvla_as_is", SMOLVLA_D)]:
            br.front = fc
            (txt, pk) = peak(lambda: br.generate(b, a.max_new_tokens)[0])
            _, ms = sync_time(lambda: br.generate(b, a.max_new_tokens), a.repeat)
            row[name] = {"text": txt, "ms": ms, "peak_gb": pk}
        rows.append(row)
        print(img.name, {k: v["text"] for k, v in row.items() if k != "image"}, flush=True)
    br.remove()
    del br
    torch.cuda.empty_cache()

    before = mem()
    m = AutoModelForImageTextToText.from_pretrained(SMOLVLM2_DIR, dtype=torch.bfloat16, attn_implementation="eager").cuda().eval()
    res["separate_added_gb"] = mem() - before
    for row, (img, pil) in zip(rows, images):
        o = original_inputs(proc, pil, a.question)
        kw = dict(input_ids=o["orig_input_ids"], pixel_values=o["orig_pixel_values"].to(torch.bfloat16),
                  pixel_attention_mask=o.get("orig_pixel_attention_mask"), max_new_tokens=a.max_new_tokens, do_sample=False)
        with torch.no_grad():
            out, pk = peak(lambda: m.generate(**kw))
            _, ms = sync_time(lambda: m.generate(**kw), a.repeat)
        row["separate_smolvlm2"] = {"text": proc.batch_decode(out[:, o["orig_input_ids"].shape[1]:], skip_special_tokens=True)[0],
                                    "ms": ms, "peak_gb": pk}
        row["A3_origfmt_equals_separate"] = row["weight_shared_A3_origfmt"]["text"] == row["separate_smolvlm2"]["text"]
        print(img.name, "separate:", repr(row["separate_smolvlm2"]["text"]), "| A3 orig-format same:", row["A3_origfmt_equals_separate"], flush=True)
    res["images"] = rows

    def med(key, field):
        return statistics.median(r[key][field] for r in rows)

    res["summary"] = {k: {"median_ms": med(k, "ms"), "max_peak_gb": max(r[k]["peak_gb"] for r in rows)}
                      for k in ("weight_shared_A3", "weight_shared_A3_origfmt", "D_smolvla_as_is", "separate_smolvlm2")}
    print(json.dumps({k: v for k, v in res.items() if k != "images"}, indent=1, ensure_ascii=False))
    if a.out:
        a.out.write_text(json.dumps(res, indent=1, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
