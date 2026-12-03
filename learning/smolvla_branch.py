"""Language branch on top of SmolVLA (docs/smolvla-branch-instructions.md, step 2).

    SmolVLA VLM layers 0..N-1 (shared, frozen)  ─┬─> action expert (SmolVLA, unchanged)
                                                 └─> original SmolVLM2 layers N..31 -> norm -> lm_head

Front: SmolVLA's own `vlm_with_expert.forward` over the prefix (expert input None). The hidden state is
taken *before* `text_model.norm` through a forward hook, because original layer N expects un-normed input.
Back: the original decoder layers N..31, final norm and lm_head loaded from the SmolVLM2 checkpoint,
run with the original RoPE (rope_theta from its config, 100k) and an explicit 4D mask.

Generation re-runs front+back on the growing sequence each step (no KV cache). Outputs are short JSON
(~20 tokens) and the language path is called twice per object, so simplicity wins over speed here.

Input-format knobs (step 4, configs A..D):
  front_rope_base   10_000 = SmolVLA as shipped, 100_000 = original
  embed_scale       True = SmolVLA (x sqrt(hidden)), False = original
  attention         "smolvla" (image+lang bidirectional, state sees all) or "causal"
  use_state         append SmolVLA's state token
With the branch disabled nothing here runs and SmolVLA behaves exactly as before.
"""
from __future__ import annotations

import json
import math
import re
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

import torch
from torch import nn

MATERIALS = ("can", "bottle", "carton")  # same names as floor_classify.CLASSES


@dataclass
class FrontConfig:
    front_rope_base: float = 10_000.0
    embed_scale: bool = True
    attention: str = "smolvla"  # or "causal"
    use_state: bool = True
    # "smolvla": one resized+padded image, 64 tokens, no special tokens, SmolVLA prompt tokens
    # "smolvla_special": same image tokens wrapped like the original (<fake_token_around_image><global-img> ... <fake_token_around_image>)
    # "original": original processor output (tiles + global image, special tokens, chat template); the
    #             batch must carry orig_input_ids / orig_pixel_values / orig_pixel_attention_mask
    #             (see original_inputs()); the SmolVLA prompt tokens are ignored.
    image_format: str = "smolvla"


SMOLVLA_D = FrontConfig()  # SmolVLA as shipped (config D)


def load_back(smolvlm2_dir: Path, start_layer: int, device="cuda", dtype=torch.bfloat16):
    """Original SmolVLM2 decoder layers [start_layer:], final norm, lm_head, rotary embedding.

    Builds only the text model from config (no 32-layer allocation of the vision tower) and copies the
    needed tensors from the safetensors file.
    """
    from safetensors import safe_open
    from transformers import AutoConfig
    from transformers.models.llama.modeling_llama import LlamaDecoderLayer, LlamaRMSNorm, LlamaRotaryEmbedding

    cfg = AutoConfig.from_pretrained(smolvlm2_dir).text_config
    cfg._attn_implementation = "eager"
    n = cfg.num_hidden_layers
    back = nn.Module()
    back.layers = nn.ModuleList([LlamaDecoderLayer(cfg, layer_idx=i) for i in range(start_layer, n)])
    back.norm = LlamaRMSNorm(cfg.hidden_size, eps=cfg.rms_norm_eps)
    back.lm_head = nn.Linear(cfg.hidden_size, cfg.vocab_size, bias=False)
    back.rotary = LlamaRotaryEmbedding(config=cfg)

    sd = {}
    with safe_open(str(smolvlm2_dir / "model.safetensors"), "pt") as f:
        for k in f.keys():
            m = re.match(r"model\.text_model\.layers\.(\d+)\.(.*)", k)
            if m and int(m.group(1)) >= start_layer:
                sd[f"layers.{int(m.group(1)) - start_layer}.{m.group(2)}"] = f.get_tensor(k)
            elif k == "model.text_model.norm.weight":
                sd["norm.weight"] = f.get_tensor(k)
            elif k == "lm_head.weight":
                sd["lm_head.weight"] = f.get_tensor(k)
    missing, unexpected = back.load_state_dict(sd, strict=False)
    missing = [m for m in missing if "rotary" not in m]
    assert not missing and not unexpected, (missing, unexpected)
    back.config = cfg
    return back.to(device=device, dtype=dtype).eval().requires_grad_(False)


def run_back(back, hidden, position_ids, mask_2d):
    """Run back layers. hidden [B,L,D] (pre-norm), position_ids [B,L], mask_2d bool [B,L,L] (True=attend)."""
    neg = torch.finfo(hidden.dtype).min
    mask4 = torch.zeros(mask_2d.shape, dtype=hidden.dtype, device=hidden.device).masked_fill(~mask_2d, neg)[:, None]
    pos_emb = back.rotary(hidden, position_ids)
    h = hidden
    for layer in back.layers:
        out = layer(h, attention_mask=mask4, position_ids=position_ids, position_embeddings=pos_emb)
        h = out[0] if isinstance(out, tuple) else out
    return back.lm_head(back.norm(h))


@contextmanager
def _rope_base(base):
    """Temporarily change the RoPE base used by SmolVLA's VLM layers (module-level apply_rope)."""
    from lerobot.policies.smolvla import smolvlm_with_expert as swe

    orig = swe.apply_rope
    swe.apply_rope = lambda x, positions, max_wavelength=base: orig(x, positions, max_wavelength=max_wavelength)
    try:
        yield
    finally:
        swe.apply_rope = orig


class SmolVLABranch(nn.Module):
    """Language head attached to a loaded SmolVLAPolicy. Shares (does not copy) its VLM layers."""

    def __init__(self, policy, smolvlm2_dir: Path, front: FrontConfig = SMOLVLA_D):
        super().__init__()
        from transformers import AutoTokenizer

        self.policy = policy
        self.vwe = policy.model.vlm_with_expert
        self.n_front = self.vwe.num_vlm_layers
        p = next(self.vwe.parameters())
        self.back = load_back(Path(smolvlm2_dir), self.n_front, device=p.device)
        self.tok = AutoTokenizer.from_pretrained(smolvlm2_dir)
        self.front = front
        self._captured = None
        self._hook = self.vwe.get_vlm_model().text_model.norm.register_forward_hook(self._capture)

    def remove(self):
        """Detach from the policy (the hook would otherwise keep this branch and its back half alive)."""
        self._hook.remove()

    def _capture(self, module, inputs, output):
        if self._capturing:
            self._captured = inputs[0]

    _capturing = False

    # ---- prefix construction -------------------------------------------------------------------
    def _embed_tokens(self, ids):
        e = self.vwe.embed_language_tokens(ids)
        return e * math.sqrt(e.shape[-1]) if self.front.embed_scale else e

    def build_prefix(self, batch):
        """Embeddings + pad/att masks for image(s), prompt and (optionally) state, SmolVLA-style.

        Mirrors VLAFlowMatching.embed_prefix but with the input-format knobs.
        """
        from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS

        m = self.policy.model
        embs, pads, atts = [], [], []
        if self.front.image_format == "original":
            e = self._original_embeds(batch)
            embs.append(e)
            pads.append(torch.ones(e.shape[:2], dtype=torch.bool, device=e.device))
            atts += [0] * e.shape[1]
        else:
            images, img_masks = self.policy.prepare_images(batch)
            special = self.front.image_format == "smolvla_special"
            for img, img_mask in zip(images, img_masks):
                e = self.vwe.embed_image(img)
                if self.front.embed_scale:
                    e = e * torch.tensor(e.shape[-1] ** 0.5, dtype=e.dtype, device=e.device)
                if special:
                    start = self._embed_tokens(m.global_image_start_token.to(e.device)[None].expand(e.shape[0], -1))
                    end = self._embed_tokens(m.image_end_token.to(e.device)[None].expand(e.shape[0], -1))
                    e = torch.cat([start.to(e.dtype), e, end.to(e.dtype)], 1)
                embs.append(e)
                pads.append(img_mask[:, None].expand(e.shape[0], e.shape[1]))
                atts += [0] * e.shape[1]
            lang_ids, lang_mask = batch[OBS_LANGUAGE_TOKENS], batch[OBS_LANGUAGE_ATTENTION_MASK]
            embs.append(self._embed_tokens(lang_ids))
            pads.append(lang_mask)
            atts += [0] * lang_ids.shape[1]
        if self.front.use_state:
            s = m.state_proj(self.policy.prepare_state(batch).to(m.state_proj.weight.dtype))
            s = s[:, None] if s.ndim == 2 else s
            embs.append(s)
            pads.append(torch.ones(s.shape[:2], dtype=torch.bool, device=s.device))
            atts += [1] * s.shape[1]
        return embs, pads, atts

    def _original_embeds(self, batch):
        """Original SmolVLM2 input embedding (tiles, special tokens, chat template) using SmolVLA's
        own vision tower/connector/embedding table (identical weights), merged like transformers does."""
        vm = self.vwe.get_vlm_model()
        ids = batch["orig_input_ids"]
        e = vm.get_input_embeddings()(ids)
        out = vm.get_image_features(batch["orig_pixel_values"].to(vm.vision_model.dtype), batch.get("orig_pixel_attention_mask"))
        feats = out.pooler_output if hasattr(out, "pooler_output") else out
        feats = torch.cat(list(feats), 0) if isinstance(feats, (list, tuple)) else feats.reshape(-1, e.shape[-1])
        mask = (ids == vm.config.image_token_id)[..., None]
        e = e.masked_scatter(mask, feats.to(e.dtype))
        return e * math.sqrt(e.shape[-1]) if self.front.embed_scale else e

    # ---- forward -------------------------------------------------------------------------------
    def logits(self, batch, gen_ids=None):
        """Next-token logits [B, V] after the prefix (+ already generated ids [B, T])."""
        from lerobot.policies.common.vla_utils import make_att_2d_masks

        embs, pads, atts = self.build_prefix(batch)
        if gen_ids is not None and gen_ids.shape[1]:
            embs.append(self._embed_tokens(gen_ids))
            pads.append(torch.ones_like(gen_ids, dtype=torch.bool))
            atts += [1] * gen_ids.shape[1]
        dtype = embs[0].dtype
        embs = torch.cat([e.to(dtype) for e in embs], 1)
        pads = torch.cat(pads, 1)
        bsz = embs.shape[0]
        if self.front.attention == "causal":
            atts = [1] * len(atts)
        att = torch.tensor(atts, dtype=torch.bool, device=embs.device)[None].expand(bsz, -1)
        mask_2d = make_att_2d_masks(pads, att)
        pos = torch.cumsum(pads, 1) - 1

        self._capturing = True
        try:
            with torch.no_grad(), _rope_base(self.front.front_rope_base):
                self.vwe.forward(attention_mask=mask_2d, position_ids=pos, inputs_embeds=[embs, None], use_cache=True)
            # use_cache=True with no cache = SmolVLA's prefix prefill path: self-attention in every
            # layer (cross-attn layers would need expert input). The returned cache is discarded.
        finally:
            self._capturing = False
        hidden = self._captured
        self._captured = None
        with torch.no_grad():
            out = run_back(self.back, hidden.to(next(self.back.parameters()).dtype), pos, mask_2d)
        # last valid position per row (generated tokens are never padding; prefix may end in padding)
        last = pads.shape[1] - 1 - torch.argmax(pads.flip(1).int(), dim=1)
        return out[torch.arange(bsz, device=out.device), last]

    # ---- KV-cached path -------------------------------------------------------------------------
    def _layers(self):
        """(layer, rope_base) for front (shared SmolVLA layers) then back (original layers 16..31)."""
        front = [(l, self.front.front_rope_base) for l in self.vwe.get_vlm_model().text_model.layers]
        cfg = self.back.config
        rp = getattr(cfg, "rope_parameters", None) or {}
        assert rp.get("rope_type", "default") == "default", rp  # plain RoPE only
        theta = float(rp.get("rope_theta") or cfg.rope_theta)
        back = [(l, theta) for l in self.back.layers]
        return front + back

    @staticmethod
    def _layer_step(layer, h, pos, mask, base, kv):
        """One decoder layer over new tokens h [B,T,D] with cached K/V.

        pos [B,T]; mask bool [B,T,Ltot] over (cached + new) keys; kv: list [k, v] ([B,L,Hkv,Dh], post-RoPE),
        empty on prefill, extended in place. Same math as SmolVLA's forward_attn_layer/eager attention
        (RoPE as rotate-half, q/k upcast to fp32 for the scores, GQA by repeating K/V heads).
        """
        from lerobot.policies.smolvla.smolvlm_with_expert import apply_rope

        at = layer.self_attn
        hd = at.head_dim
        x = layer.input_layernorm(h).to(at.q_proj.weight.dtype)
        shp = (*x.shape[:2], -1, hd)
        q = apply_rope(at.q_proj(x).view(shp), pos, max_wavelength=base)
        k = apply_rope(at.k_proj(x).view(shp), pos, max_wavelength=base)
        v = at.v_proj(x).view(shp)
        if kv:
            k, v = torch.cat([kv[0], k], 1), torch.cat([kv[1], v], 1)
        kv[:] = [k, v]
        rep = q.shape[2] // k.shape[2]
        k = k.repeat_interleave(rep, dim=2)
        v = v.repeat_interleave(rep, dim=2)
        s = torch.matmul(q.float().transpose(1, 2), k.float().transpose(1, 2).transpose(2, 3)) * hd**-0.5
        s = torch.where(mask[:, None], s, torch.finfo(s.dtype).min)
        p = torch.softmax(s, -1).to(v.dtype)
        o = torch.matmul(p, v.transpose(1, 2)).transpose(1, 2).reshape(*x.shape[:2], -1)
        h = h + at.o_proj(o.to(at.o_proj.weight.dtype))
        return h + layer.mlp(layer.post_attention_layernorm(h))

    def _run(self, h, pos, mask, cache):
        for i, (layer, base) in enumerate(self._layers()):
            h = self._layer_step(layer, h.to(layer.self_attn.q_proj.weight.dtype), pos, mask, base, cache[i])
        return self.back.lm_head(self.back.norm(h))

    @torch.no_grad()
    def generate(self, batch, max_new_tokens=32):
        """Greedy decoding with a KV cache over front and back layers. Returns list[str]."""
        from lerobot.policies.common.vla_utils import make_att_2d_masks

        embs, pads, atts = self.build_prefix(batch)
        dtype = embs[0].dtype
        embs = torch.cat([e.to(dtype) for e in embs], 1)
        pads = torch.cat(pads, 1)
        bsz, dev = embs.shape[0], embs.device
        if self.front.attention == "causal":
            atts = [1] * len(atts)
        att = torch.tensor(atts, dtype=torch.bool, device=dev)[None].expand(bsz, -1)
        mask = make_att_2d_masks(pads, att)
        pos = torch.cumsum(pads, 1) - 1
        cache = [[] for _ in self._layers()]
        out = self._run(embs, pos, mask, cache)
        last = pads.shape[1] - 1 - torch.argmax(pads.flip(1).int(), dim=1)
        logits = out[torch.arange(bsz, device=dev), last]
        next_pos = pos.max(1).values + 1

        eos = {self.tok.eos_token_id, self.tok.convert_tokens_to_ids("<end_of_utterance>")}
        done = torch.zeros(bsz, dtype=torch.bool, device=dev)
        gen = []
        for _ in range(max_new_tokens):
            nxt = logits.argmax(-1)
            nxt = torch.where(done, torch.full_like(nxt, self.tok.pad_token_id or 0), nxt)
            gen.append(nxt)
            done |= torch.tensor([int(t) in eos for t in nxt], device=dev)
            if done.all():
                break
            pads = torch.cat([pads, torch.ones(bsz, 1, dtype=torch.bool, device=dev)], 1)
            logits = self._run(self._embed_tokens(nxt[:, None]), next_pos[:, None], pads[:, None, :], cache)[:, -1]
            next_pos = next_pos + 1
        gen = torch.stack(gen, 1)
        return [self.tok.decode(g, skip_special_tokens=True) for g in gen]

    @torch.no_grad()
    def generate_nocache(self, batch, max_new_tokens=32):
        """Reference greedy decoding: recompute the whole sequence per token via SmolVLA's forward."""
        bsz = batch["observation.state"].shape[0]
        dev = batch["observation.state"].device
        gen = torch.zeros(bsz, 0, dtype=torch.long, device=dev)
        eos = {self.tok.eos_token_id, self.tok.convert_tokens_to_ids("<end_of_utterance>")}
        done = torch.zeros(bsz, dtype=torch.bool, device=dev)
        for _ in range(max_new_tokens):
            nxt = self.logits(batch, gen).argmax(-1)
            nxt = torch.where(done, torch.full_like(nxt, self.tok.pad_token_id or 0), nxt)
            gen = torch.cat([gen, nxt[:, None]], 1)
            done |= torch.tensor([int(t) in eos for t in nxt], device=dev)
            if done.all():
                break
        return [self.tok.decode(g, skip_special_tokens=True) for g in gen]


def original_inputs(processor, image, question: str, device="cuda") -> dict:
    """Batch entries for image_format="original": the original processor + chat template."""
    msgs = [{"role": "user", "content": [{"type": "image"}, {"type": "text", "text": question}]}]
    inp = processor(text=processor.apply_chat_template(msgs, add_generation_prompt=True), images=[image], return_tensors="pt")
    out = {"orig_input_ids": inp["input_ids"].to(device), "orig_pixel_values": inp["pixel_values"].to(device)}
    if "pixel_attention_mask" in inp:
        out["orig_pixel_attention_mask"] = inp["pixel_attention_mask"].to(device)
    return out


def parse_material(text: str) -> dict:
    """Parse {"material": ..., "target_id": ...}. Returns {"ok": False, "raw": text} on failure."""
    m = re.search(r"\{.*?\}", text, re.S)
    try:
        d = json.loads(m.group(0)) if m else None
    except json.JSONDecodeError:
        d = None
    if not isinstance(d, dict) or d.get("material") not in MATERIALS:
        return {"ok": False, "raw": text}
    return {"ok": True, "material": d["material"], "target_id": d.get("target_id"), "raw": text}


def material_to_task(material: str) -> str:
    """JSON material -> SmolVLA task sentence. Matches the Isaac dataset task ("pick up the can"); placing is not in it yet (D4)."""
    return f"pick up the {material}"
