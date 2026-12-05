#!/usr/bin/env bash
# Train SmolVLA once PocketDP3 (handover) has finished training, then evaluate it after the round-2 evals. From the repo root.
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
P=$PWD/train_pipeline; OUT=$P/outputs/compare_v0; LR=/home/evan/miniconda3/envs/lerobot_env/bin
while [[ ! -e "$OUT/stages/train_pdp3_hand.done" ]]; do sleep 60; done
echo "[$(date +%T)] train smolvla"
( cd "$P" && PATH=$LR:$PATH PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True lerobot-train \
    --policy.path=lerobot/smolvla_base --dataset.repo_id=local/v0cmp_full --dataset.root=data/lerobot/v0cmp_full \
    --batch_size=32 --steps=20000 --save_freq=5000 --log_freq=200 --num_workers=6 --policy.device=cuda \
    --policy.push_to_hub=false --output_dir=outputs/compare_v0/smolvla_full --job_name=smolvla_full --wandb.enable=false \
    --rename_map='{"observation.images.scene": "observation.images.camera1", "observation.images.wrist": "observation.images.camera2", "observation.images.scene_depth": "observation.images.camera3"}' \
  ) > "$OUT/logs/train_smolvla.log" 2>&1 && touch "$OUT/stages/train_smolvla.done" || { echo "train failed"; exit 1; }
while pgrep -f evals_round2.sh > /dev/null; do sleep 60; done
echo "[$(date +%T)] eval smolvla"
OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 /home/evan/miniconda3/envs/env_isaaclab/bin/python "$P/compare_v0/eval_cmp.py" \
  --name smolvla_full --trials 30 --mode full \
  --server "lerobot_env:train_pipeline/compare_v0/lerobot_server.py --checkpoint $OUT/smolvla_full/checkpoints/last/pretrained_model" \
  > "$OUT/logs/eval_smolvla_full.log" 2>&1 && touch "$OUT/stages/eval_smolvla.done"
echo "[$(date +%T)] $(grep 'success [0-9]' "$OUT/logs/eval_smolvla_full.log")"
