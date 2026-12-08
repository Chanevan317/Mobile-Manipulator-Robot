#!/usr/bin/env bash
# Round 6c (2026-12-08, user: "train and test with all act variants", then "stop training old one then ... new results
# would give better interpretations"): the 2 new-demo ACT variants not yet in rounds 6 / 6b, on the same round-6 tests
# (same seeds = same trials): act_base (depth picture) and act_rgbd (RGB-D). With round 6 (act_pc, act_base_nodepth)
# this covers all 4 inputs on the new demos. The old-demo RGB-D / point-cloud models were dropped (not trained).
# Runs IN PARALLEL with evals_round6.sh (user: "yes run two in parallel"): own policy-server port 9991 (round 6
# uses 9990); waits only for the EasyMech pick task to free the CPU. Two evals at once: ~4.5 GB GPU each.
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
P=$PWD/train_pipeline; OUT=$P/outputs/compare_v0
LR=/home/evan/miniconda3/envs/lerobot_env/bin
IS=/home/evan/miniconda3/envs/env_isaaclab/bin/python
mkdir -p "$OUT/stages" "$OUT/logs"
stage() {
  local name=$1; shift
  if [[ -e "$OUT/stages/$name.done" ]]; then echo "[skip] $name"; return 0; fi
  echo "[$(date +%F' '%T)] start $name"
  if "$@" > "$OUT/logs/$name.log" 2>&1; then touch "$OUT/stages/$name.done"; echo "[$(date +%F' '%T)] done  $name: $(grep -o 'success [0-9]*/[0-9]*' "$OUT/logs/$name.log" | tail -1)"
  else echo "[$(date +%F' '%T)] FAILED $name (see logs/$name.log)"; return 1; fi
}
while pgrep -f pick_to_tote_mono.py > /dev/null; do sleep 30; done
LRS=lerobot_env:train_pipeline/compare_v0/lerobot_server.py
ck() { echo "$OUT/$1/checkpoints/last/pretrained_model"; }
MOVED="--base_xy 0.05 --base_yaw 5 --depth_noise"
ev() { local name=$1; shift; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" --name "$name" $MOVED --port 9991 "$@"; }
N100="--trials 100 --seed 3000"
HARD="--trials 30 --seed 2000 --product_xy 0.05 --product_yaw 25"
for m in act_base act_rgbd; do
  [[ -d "$(ck $m)" ]] || { echo "no checkpoint for $m: skipped"; continue; }
  stage eval_n100_$m      ev n100_$m      $N100 --mode full --server "$LRS --checkpoint $(ck $m)"
  stage eval_hardmoved_$m ev hardmoved_$m $HARD --mode full --server "$LRS --checkpoint $(ck $m)"
done
echo "[$(date +%F' '%T)] all done"
