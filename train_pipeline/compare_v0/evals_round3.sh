#!/usr/bin/env bash
# Round 3 (2026-12-05): IK + PocketDP3, then why IK + ACT knocks the milk over. Runs AFTER smolvla_after.sh (training + its
# eval): SmolVLA training takes 10.4 GB of the 16 GB GPU, too little left for Isaac + the OWLv2 detector. From the repo root.
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
P=$PWD/train_pipeline; OUT=$P/outputs/compare_v0
IS=/home/evan/miniconda3/envs/env_isaaclab/bin/python
while pgrep -f smolvla_after.sh > /dev/null; do sleep 60; done
ev() { local name=$1; shift; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" --name "$name" "$@" > "$OUT/logs/eval_$name.log" 2>&1; echo "[$(date +%T)] $name: $(grep 'success [0-9]' "$OUT/logs/eval_$name.log")"; }
LRS=lerobot_env:train_pipeline/compare_v0/lerobot_server.py
PDS=pocketdp3:train_pipeline/compare_v0/pdp3_server.py
ev ik_pdp3 --trials 30 --mode ik --server "$PDS --checkpoint $OUT/pdp3_hand/last.ckpt" && touch "$OUT/stages/eval_ik_pdp3.done"
ev ik_with_actfull --trials 15 --mode ik --find truth --server "$LRS --checkpoint $OUT/act_full/checkpoints/last/pretrained_model"
ev ik_act_n10 --trials 15 --mode ik --find truth --server "$LRS --checkpoint $OUT/act_hand/checkpoints/last/pretrained_model --n_action_steps 10"
