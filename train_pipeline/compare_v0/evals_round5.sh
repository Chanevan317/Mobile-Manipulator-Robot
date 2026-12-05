#!/usr/bin/env bash
# Round 5 (2026-12-06): IK + ACT with the 20k-step checkpoint of act_hand (loss lowest ~15-20k, then the KL term rose).
# Same 15 trials as ik_with_actfull / ik_act_n10 (true milk position). Runs after round 4. From the repo root.
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
P=$PWD/train_pipeline; OUT=$P/outputs/compare_v0
while pgrep -f "evals_round4_hard.sh" > /dev/null; do sleep 60; done
OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 /home/evan/miniconda3/envs/env_isaaclab/bin/python "$P/compare_v0/eval_cmp.py" \
  --name ik_act_20k --trials 15 --mode ik --find truth \
  --server "lerobot_env:train_pipeline/compare_v0/lerobot_server.py --checkpoint $OUT/act_hand/checkpoints/020000/pretrained_model" \
  > "$OUT/logs/eval_ik_act_20k.log" 2>&1
echo "[$(date +%T)] ik_act_20k: $(grep 'success [0-9]' "$OUT/logs/eval_ik_act_20k.log")"
