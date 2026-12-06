#!/usr/bin/env bash
# Depth check (2026-12-06): does ACT need the depth picture? Same data and settings as act_full, but the model only sees
# the scene + wrist pictures (data/lerobot/v0cmp_nodepth = v0cmp_full's data / videos linked, metadata without
# observation.images.scene_depth). Then the normal test (30, seed 1000) and the hard test (20, seed 2000, +-5 cm / +-25 deg).
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
P=$PWD/train_pipeline; OUT=$P/outputs/compare_v0
LR=/home/evan/miniconda3/envs/lerobot_env/bin
IS=/home/evan/miniconda3/envs/env_isaaclab/bin/python
LRS=lerobot_env:train_pipeline/compare_v0/lerobot_server.py
CK=$OUT/act_nodepth/checkpoints/last/pretrained_model
echo "[$(date +%F' '%T)] train act_nodepth"
PATH=$LR:$PATH DATASET=v0cmp_nodepth JOB=compare_v0/act_nodepth STEPS=40000 SAVE_FREQ=10000 BATCH_SIZE=32 \
  bash "$P/train/train_act.sh" > "$OUT/logs/train_act_nodepth.log" 2>&1 || { echo "training FAILED"; exit 1; }
ev() { local name=$1; shift; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" --name "$name" "$@" > "$OUT/logs/eval_$name.log" 2>&1; echo "[$(date +%T)] $name: $(grep 'success [0-9]' "$OUT/logs/eval_$name.log")"; }
ev act_nodepth --trials 30 --mode full --server "$LRS --checkpoint $CK"
ev hard_act_nodepth --trials 20 --seed 2000 --product_xy 0.05 --product_yaw 25 --mode full --server "$LRS --checkpoint $CK"
echo "[$(date +%F' '%T)] all done"
