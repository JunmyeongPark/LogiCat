#!/usr/bin/env bash
# Fine-tune smolvla_base on a LeRobot dataset made by learning/smolvla/to_lerobot.py (LeRobot venv, local only).
# VLM frozen, only the action expert (+ state projection) trains: freeze_vision_encoder / train_expert_only are set
# explicitly so a LeRobot default change cannot silently unfreeze the shared front layers (weight-shared language path).
# smolvla_base was pretrained with observation.images.camera1..3; our single wrist camera is fed as camera1 (the other
# two are absent, which SmolVLA allows). Inference must feed the wrist image under the same key.
#
#   learning/smolvla/train.sh DATASET_ROOT OUTPUT_DIR [extra lerobot-train args, e.g. --steps=20000 --batch_size=8]
#
# smolvla_base_migrated: smolvla_base (5e8d12a) converted once to the processor format this LeRobot needs, from a copy
# whose config points vlm_model_name at the local SmolVLM2 (the stock one names the hub repo):
#   C=~/.cache/logicat/ckpt; mkdir $C/smolvla_base_localvlm; ln -s $C/smolvla_base/* $C/smolvla_base_localvlm/
#   (replace the config.json link by a copy with "vlm_model_name": "$C/smolvlm2_500m_video_instruct")
#   HF_HUB_OFFLINE=1 python .../lerobot/processor/migrate_policy_normalization.py \
#       --pretrained-path $C/smolvla_base_localvlm --output-dir $C/smolvla_base_migrated
# (the final model-card step needs the hub and fails offline; the model and processors are already saved by then)
set -euo pipefail
dataset=${1:?dataset root}
output=${2:?output dir}
shift 2
ckpt="$HOME/.cache/logicat/ckpt"
export HF_HUB_OFFLINE=1
exec "$HOME/.venvs/smolvla/bin/lerobot-train" \
  --policy.path="$ckpt/smolvla_base_migrated" \
  --policy.vlm_model_name="$ckpt/smolvlm2_500m_video_instruct" \
  --policy.load_vlm_weights=false \
  --policy.freeze_vision_encoder=true \
  --policy.train_expert_only=true \
  --policy.push_to_hub=false \
  --policy.device=cuda \
  --dataset.repo_id=logicat/can_pick_wrist_sim \
  --dataset.root="$dataset" \
  --dataset.video_backend=pyav \
  --rename_map='{"observation.images.wrist": "observation.images.camera1"}' \
  --output_dir="$output" \
  --job_name=logicat_can_pick \
  --num_workers=2 \
  "$@"
