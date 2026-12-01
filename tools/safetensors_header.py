"""Print tensor names/shapes/dtypes of a Hugging Face safetensors file without downloading weights.

Uses HTTP Range requests: the first 8 bytes hold the header length, then a JSON header.

    python3 tools/safetensors_header.py lerobot/smolvla_base model.safetensors > keys.json
"""
import json
import struct
import sys
import urllib.request


def fetch(url, start, end):
    req = urllib.request.Request(url, headers={"Range": f"bytes={start}-{end}"})
    with urllib.request.urlopen(req) as r:
        return r.read()


def header(repo, filename, revision="main"):
    url = f"https://huggingface.co/{repo}/resolve/{revision}/{filename}"
    (n,) = struct.unpack("<Q", fetch(url, 0, 7))
    return json.loads(fetch(url, 8, 8 + n - 1))


if __name__ == "__main__":
    h = header(sys.argv[1], sys.argv[2])
    h.pop("__metadata__", None)
    json.dump({k: {"dtype": v["dtype"], "shape": v["shape"]} for k, v in sorted(h.items())}, sys.stdout, indent=1)
