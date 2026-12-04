"""Turn a state-machine status line into one English sentence with the weight-shared language path (A3).

The state machine owns the facts (state, target class, distance, bearing, attempts); the VLM only puts them into
words. Optionally the wrist image is fed too, so the sentence can mention what is visible. Numbers and class words in
the sentence are checked against the status line; a sentence that invents one is replaced by a template.
Nothing is sent to the robot.

    HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/state_narrate.py --image frame.jpg            # demo states
    HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/state_narrate.py --image frame.jpg --blind    # image masked out
"""
import argparse
import re
import sys
import time
from pathlib import Path

import numpy as np
import torch
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from common import ARM_DIM, SMOLVLM2_DIR, load_smolvla, tokenizer  # noqa: E402
from smolvla_branch import FrontConfig, SmolVLABranch  # noqa: E402

A3 = FrontConfig(front_rope_base=10_000, embed_scale=False, attention="causal", use_state=False, image_format="smolvla_special")
CLASSES = ("can", "bottle", "carton")

INSTRUCTION = ("You narrate a floor-cleaning robot's status for its operator in one short English sentence. "
               "Use only the facts in STATE. Do not add objects or numbers.\n"
               "STATE: APPROACH | target: can, 0.42 m, right 15 deg | prev: SEARCH\n"
               "SAY: Approaching the can 0.42 m ahead, 15 degrees to the right.\n"
               "STATE: SEARCH | objects: none | 12 s\n"
               "SAY: Searching the floor; nothing found yet after 12 seconds.\n")

DEMO = [
    "SEARCH | objects: none | 8 s",
    "SEARCH | objects: can 0.61 m, bottle 0.80 m (partial)",
    "APPROACH | target: can, 0.35 m, left 20 deg | prev: SEARCH",
    "PICK | target: carton, lying | attempt 1",
    "PICK | target: can | attempt 2 | prev: PICK failed (slipped)",
    "PLACE | holding: bottle | bin: plastic",
    "ERROR | arm: no reply from motor ID 14",
]


def numbers(s):
    return {float(x) for x in re.findall(r"\d+(?:\.\d+)?", s)}


def check(state, sentence):
    """Sentence may only use numbers and class words present in the state line."""
    extra_num = numbers(sentence) - numbers(state)
    extra_cls = {c for c in CLASSES if c in sentence.lower()} - {c for c in CLASSES if c in state.lower()}
    return not extra_num and not extra_cls, sorted(extra_num), sorted(extra_cls)


def template(state):
    return "Status: " + state


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", type=Path, required=True, help="wrist frame (jpg/png)")
    ap.add_argument("--blind", action="store_true", help="mask the image out (text only)")
    ap.add_argument("--state", action="append", help="status line(s); default: demo states")
    ap.add_argument("--max-new-tokens", type=int, default=32)
    a = ap.parse_args()

    from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS

    p, keys = load_smolvla(n_cams=1)
    p.eval()
    br = SmolVLABranch(p, SMOLVLM2_DIR, A3)
    tk = tokenizer()
    h, w = p.config.input_features[keys[0]].shape[1:]
    img = torch.from_numpy(np.array(Image.open(a.image).convert("RGB").resize((w, h)))).permute(2, 0, 1)[None]
    img = img.float().div(255).cuda()
    if a.blind:
        prep = p.prepare_images
        p.prepare_images = lambda b: ([i for i in prep(b)[0]], [torch.zeros_like(m) for m in prep(b)[1]])

    for k, state in enumerate(a.state or DEMO):
        q = tk([f"User: {INSTRUCTION}STATE: {state}\nSAY:<end_of_utterance>\nAssistant:"], return_tensors="pt")
        b = {OBS_LANGUAGE_TOKENS: q["input_ids"].cuda(), OBS_LANGUAGE_ATTENTION_MASK: q["attention_mask"].bool().cuda(),
             "observation.state": torch.zeros(1, ARM_DIM, device="cuda"), keys[0]: img}
        torch.cuda.synchronize()
        t = time.perf_counter()
        text = br.generate(b, a.max_new_tokens)[0].strip().split("\n")[0]
        torch.cuda.synchronize()
        dt = time.perf_counter() - t
        ok, en, ec = check(state, text)
        print(f"[{k}] {dt * 1000:4.0f} ms  STATE {state}\n      VLM  {text!r}"
              + ("" if ok else f"\n      REJECTED (numbers {en}, classes {ec}) -> {template(state)!r}"), flush=True)
    br.remove()


if __name__ == "__main__":
    main()
