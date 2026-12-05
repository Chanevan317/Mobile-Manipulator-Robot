#!/usr/bin/env bash
# Round 2 evals (2026-12-05, after the normalizer + stale-render fixes). From the repo root.
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
P=$PWD/train_pipeline; OUT=$P/outputs/compare_v0
IS=/home/evan/miniconda3/envs/env_isaaclab/bin/python
ev() { local name=$1; shift; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" --name "$name" --trials 30 "$@" > "$OUT/logs/eval_$name.log" 2>&1 && touch "$OUT/stages/eval_$name.done"; echo "[$(date +%T)] $name: $(grep 'success [0-9]' "$OUT/logs/eval_$name.log")"; }
LRS=lerobot_env:train_pipeline/compare_v0/lerobot_server.py
PDS=pocketdp3:train_pipeline/compare_v0/pdp3_server.py
ev pdp3_full --mode full --server "$PDS --checkpoint $OUT/pdp3_full/last.ckpt"
ev ik_act_truth --mode ik --find truth --server "$LRS --checkpoint $OUT/act_hand/checkpoints/last/pretrained_model"
while [[ ! -e "$OUT/stages/train_pdp3_hand.done" ]]; do sleep 60; done
ev ik_pdp3 --mode ik --server "$PDS --checkpoint $OUT/pdp3_hand/last.ckpt"
