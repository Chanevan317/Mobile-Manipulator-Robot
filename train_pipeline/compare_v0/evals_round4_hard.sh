#!/usr/bin/env bash
# Round 4 (2026-12-05): a HARDER test to separate the approaches (all three "policy only" ones got 30 / 30 on the normal
# test). Milk moved up to +-5 cm and turned up to +-25 deg: outside the training range (+-3 cm / +-15 deg). 20 trials each,
# seed 2000 (other trials than before). The planner (camera) is the reference: it shows which trials can be done at all.
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
P=$PWD/train_pipeline; OUT=$P/outputs/compare_v0
IS=/home/evan/miniconda3/envs/env_isaaclab/bin/python
while pgrep -f "evals_round3.sh|smolvla_after.sh" > /dev/null; do sleep 60; done
H="--trials 20 --seed 2000 --product_xy 0.05 --product_yaw 25"
ev() { local name=$1; shift; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" --name "$name" $H "$@" > "$OUT/logs/eval_$name.log" 2>&1; echo "[$(date +%T)] $name: $(grep 'success [0-9]' "$OUT/logs/eval_$name.log")"; }
LRS=lerobot_env:train_pipeline/compare_v0/lerobot_server.py
PDS=pocketdp3:train_pipeline/compare_v0/pdp3_server.py
ev hard_planner_camera --mode planner --find camera
ev hard_act_full  --mode full --server "$LRS --checkpoint $OUT/act_full/checkpoints/last/pretrained_model"
ev hard_pdp3_full --mode full --server "$PDS --checkpoint $OUT/pdp3_full/last.ckpt"
ev hard_smolvla_full --mode full --server "$LRS --checkpoint $OUT/smolvla_full/checkpoints/last/pretrained_model"
ev hard_ik_pdp3 --mode ik --server "$PDS --checkpoint $OUT/pdp3_hand/last.ckpt"
ev hard_ik_act  --mode ik --server "$LRS --checkpoint $OUT/act_hand/checkpoints/last/pretrained_model"
