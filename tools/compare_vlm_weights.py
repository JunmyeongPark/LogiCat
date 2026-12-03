"""Compare SmolVLA's shared VLM tensors with the original SmolVLM2 checkpoint (numpy only).

SmolVLA key = PREFIX + original key. SmolVLA stores BF16, the original F32, so the original
is rounded to BF16 (round-to-nearest-even) before comparing bit patterns.

    python3 tools/compare_vlm_weights.py smolvla.safetensors smolvlm2.safetensors
"""
import json
import struct
import sys
from collections import defaultdict

import numpy as np

PREFIX = "model.vlm_with_expert.vlm."


def load_header(path):
    with open(path, "rb") as f:
        (n,) = struct.unpack("<Q", f.read(8))
        return json.loads(f.read(n)), 8 + n


def read(path, base, meta):
    s, e = meta["data_offsets"]
    with open(path, "rb") as f:
        f.seek(base + s)
        buf = f.read(e - s)
    dt = {"BF16": np.uint16, "F32": np.float32}[meta["dtype"]]
    return np.frombuffer(buf, dtype=dt)


def f32_to_bf16_bits(x):
    u = x.view(np.uint32).astype(np.uint64)
    u = u + 0x7FFF + ((u >> 16) & 1)
    return (u >> 16).astype(np.uint16)


def bf16_bits_to_f32(b):
    return (b.astype(np.uint32) << 16).view(np.float32)


def module(key):
    parts = key.split(".")
    if "layers" in parts:
        i = parts.index("layers")
        return ".".join(parts[1:i]) + f".layers[{'vision' if 'vision_model' in key else 'text'}]"
    return ".".join(parts[1:3]) if parts[0] == "model" else parts[0]


def main(svla_path, vlm_path):
    sh, sb = load_header(svla_path)
    vh, vb = load_header(vlm_path)
    stats = defaultdict(lambda: [0, 0, 0.0, 0.0])  # tensors, exact, max_abs_diff, max_abs_ref
    for k in sorted(sh):
        if not k.startswith(PREFIX):
            continue
        ok = k[len(PREFIX):]
        a = read(svla_path, sb, sh[k])
        b = read(vlm_path, vb, vh[ok])
        assert sh[k]["dtype"] == "BF16" and vh[ok]["dtype"] == "F32", k
        bb = f32_to_bf16_bits(b)
        st = stats[module(ok)]
        st[0] += 1
        st[1] += int(np.array_equal(a, bb))
        st[2] = max(st[2], float(np.max(np.abs(bf16_bits_to_f32(a) - b))))
        st[3] = max(st[3], float(np.max(np.abs(b))))
    print(f"{'module':45s} {'tensors':>7s} {'exact':>6s} {'max|diff|':>11s} {'max|w|':>9s}")
    for m, (n, ex, d, r) in sorted(stats.items()):
        print(f"{m:45s} {n:7d} {ex:6d} {d:11.3e} {r:9.3e}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
