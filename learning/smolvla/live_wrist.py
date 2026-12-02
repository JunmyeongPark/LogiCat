"""Run the weight-shared language path (A3) and SmolVLA on live wrist D435 frames. Nothing is sent to the robot.

Pulls JPEG frames from tools/wrist_cam_mjpeg.py on the Pi, asks the language path for the material,
turns it into the SmolVLA task sentence, and runs one action chunk. smolvla_base is not fine-tuned on
this robot yet and the state is zeros, so the actions are only printed (shape, first step, latency).

    HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/live_wrist.py --url http://pa01.local:8080/stream --n 5

Interactive (type a sentence; it is used as the language-path question and as the SmolVLA task, on a fresh frame):

    HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/live_wrist.py -i
"""
import argparse
import io
import sys
import time
import urllib.request
from pathlib import Path

import numpy as np
import torch
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from common import ARM_DIM, SMOLVLM2_DIR, load_smolvla, tokenizer  # noqa: E402
from smolvla_branch import FrontConfig, SmolVLABranch, material_to_task, parse_material  # noqa: E402

A3 = FrontConfig(front_rope_base=10_000, embed_scale=False, attention="causal", use_state=False, image_format="smolvla_special")
QUESTION = ('What material is the main object on the floor: plastic, paper, or can? '
            'Answer in JSON like {"material": "can"}.')


def grab_jpeg(url, timeout=5.0):
    """Read one JPEG frame from a multipart MJPEG stream."""
    with urllib.request.urlopen(url, timeout=timeout) as r:
        buf = b""
        while True:
            buf += r.read(4096)
            a = buf.find(b"\xff\xd8")
            b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
            if b >= 0:
                return Image.open(io.BytesIO(buf[a:b + 2])).convert("RGB")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://pa01.local:8080/stream")
    ap.add_argument("--question", default=QUESTION)
    ap.add_argument("--n", type=int, default=3, help="number of frames")
    ap.add_argument("--max-new-tokens", type=int, default=24)
    ap.add_argument("--save-dir", type=Path)
    ap.add_argument("-i", "--interactive", action="store_true", help="read sentences from the terminal")
    ap.add_argument("--full", action="store_true", help="print every step of the action chunk")
    a = ap.parse_args()

    from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS

    p, keys = load_smolvla(n_cams=1)
    p.eval()
    br = SmolVLABranch(p, SMOLVLM2_DIR, A3)
    tk = tokenizer()
    h, w = p.config.input_features[keys[0]].shape[1:]
    q = tk([f"User: {a.question}<end_of_utterance>\nAssistant:"], return_tensors="pt")
    if a.save_dir:
        a.save_dir.mkdir(parents=True, exist_ok=True)

    def frame_tensor(pil):
        return torch.from_numpy(np.asarray(pil.resize((w, h)))).permute(2, 0, 1)[None].float().div(255).cuda()

    if a.interactive:
        interactive(a, p, br, tk, keys, frame_tensor)
        br.remove()
        return

    for k in range(a.n):
        pil = grab_jpeg(a.url)
        if a.save_dir:
            pil.save(a.save_dir / f"frame_{k:02d}.jpg")
        img = torch.from_numpy(np.asarray(pil.resize((w, h)))).permute(2, 0, 1)[None].float().div(255).cuda()
        state = torch.zeros(1, ARM_DIM, device="cuda")

        b = {OBS_LANGUAGE_TOKENS: q["input_ids"].cuda(), OBS_LANGUAGE_ATTENTION_MASK: q["attention_mask"].bool().cuda(),
             "observation.state": state, keys[0]: img}
        torch.cuda.synchronize()
        t = time.perf_counter()
        text = br.generate(b, a.max_new_tokens)[0]
        torch.cuda.synchronize()
        t_lang = time.perf_counter() - t

        m = parse_material(text)
        task = material_to_task(m["material"]) if m["ok"] else "pick the item and place it in the bin"
        tt = tk([task + "\n"], padding="max_length", padding_side="right", max_length=p.config.tokenizer_max_length,
                truncation=True, return_tensors="pt")
        b_act = {OBS_LANGUAGE_TOKENS: tt["input_ids"].cuda(), OBS_LANGUAGE_ATTENTION_MASK: tt["attention_mask"].bool().cuda(),
                 "observation.state": state, keys[0]: img}
        torch.cuda.synchronize()
        t = time.perf_counter()
        with torch.no_grad():
            chunk = p.predict_action_chunk(b_act)
        torch.cuda.synchronize()
        t_act = time.perf_counter() - t

        first = chunk[0, 0].float().cpu().numpy().round(3).tolist()
        print(f"[{k}] language {t_lang:.2f}s: {text!r}")
        print(f"    material: {m.get('material') if m['ok'] else 'parse failed'} -> task: {task!r}")
        print(f"    action chunk {tuple(chunk.shape)} in {t_act * 1000:.0f} ms, first step {first} (not sent)", flush=True)
    br.remove()


def interactive(a, p, br, tk, keys, frame_tensor):
    from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS

    names = ["joint1", "joint2", "joint3", "joint4", "gripper"]
    print("Type a sentence (empty line or Ctrl-D to quit). ACTION is printed only; nothing is sent to the robot.")
    k = 0
    while True:
        try:
            line = input("\nTEXT> ").strip()
        except EOFError:
            break
        if not line:
            break
        pil = grab_jpeg(a.url)
        if a.save_dir:
            pil.save(a.save_dir / f"interactive_{k:02d}.jpg")
        img = frame_tensor(pil)
        state = torch.zeros(1, ARM_DIM, device="cuda")

        q = tk([f"User: {line}<end_of_utterance>\nAssistant:"], return_tensors="pt")
        b = {OBS_LANGUAGE_TOKENS: q["input_ids"].cuda(), OBS_LANGUAGE_ATTENTION_MASK: q["attention_mask"].bool().cuda(),
             "observation.state": state, keys[0]: img}
        torch.cuda.synchronize()
        t = time.perf_counter()
        text = br.generate(b, a.max_new_tokens)[0].strip()
        torch.cuda.synchronize()
        t_lang = time.perf_counter() - t

        tt = tk([line + "\n"], padding="max_length", padding_side="right", max_length=p.config.tokenizer_max_length,
                truncation=True, return_tensors="pt")
        b_act = {OBS_LANGUAGE_TOKENS: tt["input_ids"].cuda(), OBS_LANGUAGE_ATTENTION_MASK: tt["attention_mask"].bool().cuda(),
                 "observation.state": state, keys[0]: img}
        torch.cuda.synchronize()
        t = time.perf_counter()
        with torch.no_grad():
            chunk = p.predict_action_chunk(b_act)[0].float().cpu().numpy()
        torch.cuda.synchronize()
        t_act = time.perf_counter() - t

        print(f"TEXT  ({t_lang:.2f}s): {text}")
        print(f"ACTION ({t_act * 1000:.0f} ms, {chunk.shape[0]} steps x {chunk.shape[1]}, not sent):")
        print("  " + "  ".join(f"{n:>8}" for n in ["step"] + names))
        rows = range(chunk.shape[0]) if a.full else [0, 1, 2, chunk.shape[0] // 2, chunk.shape[0] - 1]
        for r in rows:
            print("  " + "  ".join([f"{r:>8d}"] + [f"{v:8.3f}" for v in chunk[r]]))
        print("  " + "  ".join([f"{'min':>8}"] + [f"{v:8.3f}" for v in chunk.min(0)]))
        print("  " + "  ".join([f"{'max':>8}"] + [f"{v:8.3f}" for v in chunk.max(0)]))
        k += 1


if __name__ == "__main__":
    main()
