"""Branch (original-format front, A) vs. a separately loaded SmolVLM2 on the same input.

Same checkpoint + same input should give the same output. Compares next-token logits and greedy text
in fp32 and bf16 (both with eager attention).

    ~/.venvs/smolvla/bin/python learning/smolvla/compare_separate.py IMAGE "question"
"""
import sys
from pathlib import Path

import torch
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from common import SMOLVLM2_DIR, load_smolvla  # noqa: E402
from smolvla_branch import FrontConfig, SmolVLABranch, original_inputs  # noqa: E402


def main(image, question, max_new_tokens=24):
    from transformers import AutoModelForImageTextToText, AutoProcessor

    pil = Image.open(image).convert("RGB")
    proc = AutoProcessor.from_pretrained(SMOLVLM2_DIR)
    for dt in (torch.float32, torch.bfloat16):
        p, _ = load_smolvla(n_cams=1)
        p.eval().to(dt)
        br = SmolVLABranch(p, SMOLVLM2_DIR, FrontConfig(100_000, False, "causal", False, "original"))
        br.back.to(dt)
        m = AutoModelForImageTextToText.from_pretrained(SMOLVLM2_DIR, dtype=dt, attn_implementation="eager").cuda().eval()
        b = {"observation.state": torch.zeros(1, 5, device="cuda")}
        b.update(original_inputs(proc, pil, question))
        kw = dict(input_ids=b["orig_input_ids"], pixel_values=b["orig_pixel_values"].to(dt),
                  pixel_attention_mask=b.get("orig_pixel_attention_mask"))
        with torch.no_grad():
            ref = m(**kw).logits[0, -1].float()
            got = br.logits(b)[0].float()
            sep = m.generate(**kw, max_new_tokens=max_new_tokens, do_sample=False)
        sep_txt = proc.batch_decode(sep[:, b["orig_input_ids"].shape[1]:], skip_special_tokens=True)[0]
        br_txt = br.generate(b, max_new_tokens)[0]
        print(f"[{str(dt)[6:]}] first-token max|logit diff| {(got - ref).abs().max().item():.3e}, "
              f"top-5 same={torch.equal(got.topk(5).indices, ref.topk(5).indices)}, text same={sep_txt == br_txt}")
        print(f"  separate: {sep_txt!r}\n  branch:   {br_txt!r}")
        br.remove()
        del p, br, m
        torch.cuda.empty_cache()


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
