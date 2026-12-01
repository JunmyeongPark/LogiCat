"""Measure SmolVLA inference latency/VRAM and training-step VRAM on this GPU.

    ~/.venvs/smolvla/bin/python learning/smolvla/bench_memory.py --out learning/smolvla/bench-memory.json

Training follows the frozen-VLM rule (train_expert_only): only parameters with requires_grad train.
Peak VRAM is torch.cuda.max_memory_allocated (allocator view; nvidia-smi shows more).
"""
import argparse
import json
import sys
import time
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import dummy_batch, load_smolvla  # noqa: E402

GB = 1024**3


def peak_reset():
    torch.cuda.synchronize()
    torch.cuda.empty_cache()
    torch.cuda.reset_peak_memory_stats()


def bench_inference(policy, keys, n=20):
    b = dummy_batch(policy, keys, 1)
    policy.eval()
    for _ in range(3):
        policy.predict_action_chunk(dict(b))
    peak_reset()
    ts = []
    for _ in range(n):
        torch.cuda.synchronize()
        t = time.perf_counter()
        a = policy.predict_action_chunk(dict(b))
        torch.cuda.synchronize()
        ts.append(time.perf_counter() - t)
    ts.sort()
    return {
        "chunk_shape": list(a.shape),
        "latency_ms_median": 1000 * ts[len(ts) // 2],
        "latency_ms_max": 1000 * ts[-1],
        "peak_vram_gb": torch.cuda.max_memory_allocated() / GB,
    }


def bench_train(policy, keys, batch_size, steps=3, grad_ckpt=False):
    policy.train()
    params = [p for p in policy.parameters() if p.requires_grad]
    opt = torch.optim.AdamW(params, lr=1e-4)
    peak_reset()
    try:
        for _ in range(steps):
            b = dummy_batch(policy, keys, batch_size, with_action=True)
            with torch.autocast("cuda", dtype=torch.bfloat16):
                loss, _ = policy.forward(b)
            loss.backward()
            opt.step()
            opt.zero_grad(set_to_none=True)
        torch.cuda.synchronize()
        out = {"ok": True, "loss": float(loss), "peak_vram_gb": torch.cuda.max_memory_allocated() / GB}
    except torch.OutOfMemoryError:
        out = {"ok": False, "error": "OOM"}
    del opt
    peak_reset()
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path)
    ap.add_argument("--batches", type=int, nargs="+", default=[1, 2, 4, 8, 16])
    a = ap.parse_args()

    res = {
        "gpu": torch.cuda.get_device_name(),
        "total_vram_gb": torch.cuda.get_device_properties(0).total_memory / GB,
        "torch": torch.__version__,
    }
    for n_cams in (1, 3):
        policy, keys = load_smolvla(n_cams=n_cams)
        n_total = sum(p.numel() for p in policy.parameters())
        n_train = sum(p.numel() for p in policy.parameters() if p.requires_grad)
        r = {
            "params_total_m": n_total / 1e6,
            "params_trainable_m": n_train / 1e6,
            "weights_vram_gb": torch.cuda.memory_allocated() / GB,
            "inference": bench_inference(policy, keys),
            "train": {},
        }
        for bs in a.batches:
            r["train"][bs] = bench_train(policy, keys, bs)
            print(n_cams, bs, r["train"][bs], flush=True)
            if not r["train"][bs]["ok"]:
                break
        res[f"cams_{n_cams}"] = r
        del policy
        peak_reset()
    print(json.dumps(res, indent=1))
    if a.out:
        a.out.write_text(json.dumps(res, indent=1) + "\n")


if __name__ == "__main__":
    main()
