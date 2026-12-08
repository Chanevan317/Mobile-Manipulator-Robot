#!/usr/bin/env bash
# Round 6 (2026-12-08, user: "act + point cloud seem to crush all other competitors" -> "yes run both tests"): is the
# point-cloud ACT really better than colour-only ACT, or is 28 vs 27 / 30 chance? No new training.
#   1. MORE TRIES: 100 trials (seed 3000: other milk placements than every test before), robot moved +-5 cm / +-5 deg,
#      Gemini 2 depth noise: act_pc and act_base_nodepth.
#   2. HARD + MOVED: milk +-5 cm / +-25 deg (outside the training range, as round 4) AND the robot moved, 30 trials
#      (seed 2000), noise: the same two + the planner with the camera (which trials can be done at all).
# Stages leave outputs/compare_v0/stages/<name>.done (run again to continue after a stop).
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
P=$PWD/train_pipeline; OUT=$P/outputs/compare_v0
IS=/home/evan/miniconda3/envs/env_isaaclab/bin/python
mkdir -p "$OUT/stages" "$OUT/logs"
stage() {
  local name=$1; shift
  if [[ -e "$OUT/stages/$name.done" ]]; then echo "[skip] $name"; return 0; fi
  echo "[$(date +%F' '%T)] start $name"
  if "$@" > "$OUT/logs/$name.log" 2>&1; then touch "$OUT/stages/$name.done"; echo "[$(date +%F' '%T)] done  $name: $(grep -o 'success [0-9]*/[0-9]*' "$OUT/logs/$name.log" | tail -1)"
  else echo "[$(date +%F' '%T)] FAILED $name (see logs/$name.log)"; fi
}
LRS=lerobot_env:train_pipeline/compare_v0/lerobot_server.py
ck() { echo "$OUT/$1/checkpoints/last/pretrained_model"; }
MOVED="--base_xy 0.05 --base_yaw 5 --depth_noise"
ev() { local name=$1; shift; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" --name "$name" $MOVED "$@"; }
N100="--trials 100 --seed 3000"
HARD="--trials 30 --seed 2000 --product_xy 0.05 --product_yaw 25"

stage eval_n100_act_pc         ev n100_act_pc          $N100 --mode full --server "$LRS --checkpoint $(ck act_pc)"
stage eval_n100_act_nodepth    ev n100_act_nodepth     $N100 --mode full --server "$LRS --checkpoint $(ck act_base_nodepth)"
stage eval_hardmoved_planner   ev hardmoved_planner    $HARD --mode planner --find camera
stage eval_hardmoved_act_pc    ev hardmoved_act_pc     $HARD --mode full --server "$LRS --checkpoint $(ck act_pc)"
stage eval_hardmoved_act_nodepth ev hardmoved_act_nodepth $HARD --mode full --server "$LRS --checkpoint $(ck act_base_nodepth)"
echo "[$(date +%F' '%T)] all done"
