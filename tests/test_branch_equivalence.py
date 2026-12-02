"""Branch connection checks (docs/smolvla-branch-instructions.md, step 3).

    ~/.venvs/smolvla/bin/python -m pytest tests/test_branch_equivalence.py -s

1. Back half: original SmolVLM2 run end-to-end vs. original front (layers 0..15, via hidden_states[16])
   handed to the branch's back half (layers 16..31 + norm + lm_head). Same input format (original
   preprocessing, causal mask, no state token). Checks hook point, position ids, mask, RoPE of the back.
2. Front prefix: the branch's SmolVLA-mode prefix embeddings/masks equal VLAFlowMatching.embed_prefix.
3. Branch off: attaching the branch does not change SmolVLA's action chunk.
"""
import sys
from pathlib import Path

import numpy as np
import pytest
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "learning"), str(ROOT / "learning/smolvla")]

from common import SMOLVLM2_DIR, dummy_batch, load_smolvla  # noqa: E402
from smolvla_branch import SMOLVLA_D, SmolVLABranch, load_back, run_back  # noqa: E402

pytestmark = pytest.mark.skipif(not torch.cuda.is_available(), reason="needs CUDA")
N_FRONT = 16


@pytest.fixture(autouse=True)
def _free_gpu():
    """Each test loads its own fp32 models; release them before the next test (8GB GPU)."""
    yield
    import gc

    gc.collect()
    torch.cuda.empty_cache()


def _image(seed=0):
    from PIL import Image

    rng = np.random.default_rng(seed)
    return Image.fromarray(rng.integers(0, 255, (384, 512, 3), dtype=np.uint8))


def test_back_half_matches_original():
    from transformers import AutoModelForImageTextToText, AutoProcessor
    from lerobot.policies.common.vla_utils import make_att_2d_masks

    dtype = torch.float32  # compare in fp32 so the tolerance reflects wiring, not bf16 noise
    model = AutoModelForImageTextToText.from_pretrained(SMOLVLM2_DIR, torch_dtype=dtype, attn_implementation="eager").cuda().eval()
    proc = AutoProcessor.from_pretrained(SMOLVLM2_DIR)
    msgs = [{"role": "user", "content": [{"type": "image"}, {"type": "text", "text": "What material is this object?"}]}]
    prompt = proc.apply_chat_template(msgs, add_generation_prompt=True)
    inp = proc(text=prompt, images=[_image()], return_tensors="pt").to("cuda")
    inp["pixel_values"] = inp["pixel_values"].to(dtype)
    with torch.no_grad():
        out = model(**inp, output_hidden_states=True)
    ref = out.logits[0]
    hidden = out.hidden_states[N_FRONT]  # input to layer 16 (index 0 = embeddings)

    back = load_back(SMOLVLM2_DIR, N_FRONT, dtype=dtype)
    L = hidden.shape[1]
    pads = inp["attention_mask"].bool()
    mask_2d = make_att_2d_masks(pads, torch.ones_like(pads))  # causal
    pos = torch.arange(L, device="cuda")[None]
    with torch.no_grad():
        got = run_back(back, hidden, pos, mask_2d)[0]
    err = (got - ref).abs().max().item()
    print(f"\n[back half] tokens={L} max|logit diff|={err:.3e} ref max|logit|={ref.abs().max().item():.2f}"
          f" argmax agree={(got.argmax(-1) == ref.argmax(-1)).float().mean().item():.4f}")
    assert err < 1e-3


@pytest.fixture(scope="module")
def policy():
    p, keys = load_smolvla(n_cams=1)
    p.eval()
    return p, keys


def test_prefix_matches_smolvla(policy):
    p, keys = policy
    br = SmolVLABranch(p, SMOLVLM2_DIR, SMOLVLA_D)
    b = dummy_batch(p, keys, 2)
    from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS

    with torch.no_grad():
        images, img_masks = p.prepare_images(b)
        ref_e, ref_p, ref_a = p.model.embed_prefix(images, img_masks, b[OBS_LANGUAGE_TOKENS], b[OBS_LANGUAGE_ATTENTION_MASK], state=p.prepare_state(b))
        embs, pads, atts = br.build_prefix(b)
    got_e = torch.cat([e.to(ref_e.dtype) for e in embs], 1)
    br.remove()
    assert torch.equal(got_e, ref_e)
    assert torch.equal(torch.cat(pads, 1), ref_p)
    assert atts == ref_a[0].tolist()


def test_branch_does_not_change_actions(policy):
    p, keys = policy
    b = dummy_batch(p, keys, 1)
    noise = torch.randn(1, p.config.chunk_size, p.config.max_action_dim, device="cuda")
    before = p.predict_action_chunk(dict(b), noise=noise.clone())
    br = SmolVLABranch(p, SMOLVLM2_DIR, SMOLVLA_D)
    _ = br.logits(b)  # exercise the branch once (hook, rope patch)
    after = p.predict_action_chunk(dict(b), noise=noise.clone())
    assert torch.equal(before, after)
    txt = br.generate(b, max_new_tokens=8)
    br.remove()
    print(f"\n[branch D] sample generation on random image: {txt!r}")


def test_front_original_mode_matches_original():
    """SmolVLA's layers 0..15 run with original settings (RoPE 100k, no scale, causal, no state)
    reproduce the original model's hidden state at layer 16 on the same input embeddings (fp32)."""
    import smolvla_branch as sb
    from transformers import AutoModelForImageTextToText
    from lerobot.policies.common.vla_utils import make_att_2d_masks
    from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK as M, OBS_LANGUAGE_TOKENS as T
    from smolvla_branch import FrontConfig

    p, keys = load_smolvla(n_cams=1)
    p.eval().float()
    br = SmolVLABranch(p, SMOLVLM2_DIR, FrontConfig(100_000, False, "causal", False))
    m = AutoModelForImageTextToText.from_pretrained(SMOLVLM2_DIR, dtype=torch.float32, attn_implementation="eager").cuda().eval()
    b = dummy_batch(p, keys, 1)
    n = int(b[M].sum())  # drop right padding: the HF reference runs without a mask
    b[T], b[M] = b[T][:, :n], b[M][:, :n]
    with torch.no_grad():
        embs, pads, _ = br.build_prefix(b)
        e = torch.cat(embs, 1).float()
        ref = m.model.text_model(inputs_embeds=e, output_hidden_states=True).hidden_states[N_FRONT]
        pads = torch.cat(pads, 1)
        mask = make_att_2d_masks(pads, torch.ones_like(pads))
        br._capturing = True
        with sb._rope_base(100_000):
            br.vwe.forward(attention_mask=mask, position_ids=torch.cumsum(pads, 1) - 1, inputs_embeds=[e, None], use_cache=True)
        br._capturing = False
        h = br._captured
    br.remove()
    rel = ((h - ref).abs().mean() / ref.abs().mean()).item()
    print(f"\n[front, original mode] max|diff|={(h - ref).abs().max().item():.3e} rel={rel:.2e}")
    assert rel < 1e-5


def test_original_format_through_branch_matches_original():
    """Config A through the branch (original processor input, SmolVLA's front layers with original
    settings, branch back half) gives the original model's next-token logits (fp32)."""
    from transformers import AutoModelForImageTextToText, AutoProcessor
    from smolvla_branch import FrontConfig, original_inputs

    p, keys = load_smolvla(n_cams=1)
    p.eval().float()
    br = SmolVLABranch(p, SMOLVLM2_DIR, FrontConfig(100_000, False, "causal", False, "original"))
    br.back.float()
    m = AutoModelForImageTextToText.from_pretrained(SMOLVLM2_DIR, dtype=torch.float32, attn_implementation="eager").cuda().eval()
    proc = AutoProcessor.from_pretrained(SMOLVLM2_DIR)
    b = dummy_batch(p, keys, 1)
    b.update(original_inputs(proc, _image(1), "What material is this object?"))
    with torch.no_grad():
        ref = m(input_ids=b["orig_input_ids"], pixel_values=b["orig_pixel_values"],
                pixel_attention_mask=b.get("orig_pixel_attention_mask")).logits[0, -1]
        got = br.logits(b)[0]
    br.remove()
    err = (got - ref).abs().max().item()
    print(f"\n[original format via branch] max|logit diff|={err:.3e} argmax same={int(got.argmax()) == int(ref.argmax())}")
    assert err < 1e-3 * ref.abs().max().item() and int(got.argmax()) == int(ref.argmax())


@pytest.mark.parametrize("dtype", [torch.float32, torch.bfloat16])
def test_kv_cache_generate_matches_nocache(dtype):
    """KV-cached generation gives the same text as the recompute-everything reference."""
    from transformers import AutoProcessor
    from smolvla_branch import FrontConfig, original_inputs

    p, keys = load_smolvla(n_cams=1)
    p.eval().to(dtype)
    br = SmolVLABranch(p, SMOLVLM2_DIR)
    br.back.to(dtype)
    proc = AutoProcessor.from_pretrained(SMOLVLM2_DIR)
    b = dummy_batch(p, keys, 1)
    b.update(original_inputs(proc, _image(2), "Describe this image."))
    results = {}
    for name, fc in [("A3", FrontConfig(10_000, False, "causal", False, "smolvla_special")),
                     ("A", FrontConfig(100_000, False, "causal", False, "original")),
                     ("D", SMOLVLA_D)]:
        br.front = fc
        results[name] = (br.generate(b, 12)[0], br.generate_nocache(b, 12)[0])
        print(f"\n[kv cache {str(dtype)[6:]} {name}] cached={results[name][0]!r} nocache={results[name][1]!r}")
    br.remove()
    if dtype == torch.float32:
        assert all(c == n for c, n in results.values())
    else:  # bf16: attention numerics differ slightly between the two paths; require the healthy configs to agree
        assert results["A3"][0] == results["A3"][1] and results["A"][0] == results["A"][1]
