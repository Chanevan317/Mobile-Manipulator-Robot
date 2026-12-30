#!/usr/bin/env bash
# Reruns on the STEADY test scenes (eval.py --steady_frames 40, default since 2026-12-30 22:04): every trial now starts only
# when all objects are still, so the comparisons stay paired. The gripper-only unseen + 16-step tests (run_gripper.sh) and
# the v1 tests already use it; this adds the old Diffusion baseline, the planner reference and the gripper-only train test.
#   bash train_pipeline/shape_v0/run_steady.sh        (waits for run_gripper.sh; stages in outputs/shape_v0/stages/)
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
S=train_pipeline/shape_v0; OUT=outputs/shape_v0; E=~/miniconda3/envs; IS=$E/env_isaaclab/bin/python
mkdir -p "$OUT/stages" "$OUT/logs"
stage() {
  local name=$1; shift
  if [[ -e "$OUT/stages/$name.done" ]]; then echo "[skip] $name"; return 0; fi
  echo "[$(date +%F' '%T)] start $name"
  if "$@" > "$OUT/logs/$name.log" 2>&1; then touch "$OUT/stages/$name.done"
    echo "[$(date +%F' '%T)] done  $name $(grep -o 'success [0-9]*/[0-9]*' "$OUT/logs/$name.log" | tail -1)"
  else echo "[$(date +%F' '%T)] FAILED $name (see $OUT/logs/$name.log)"; return 1; fi
}
while pgrep -f "run_gripper.sh" > /dev/null; do sleep 60; done
ev() { local name=$1 split=$2 seed=$3; shift 3
  OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS $S/eval.py --name "$name" --split $split --trials 50 --seed $seed "$@"; }
G="lerobot_env:$S/policy_server.py --checkpoint $OUT/diffusion_gripper/checkpoints/last/pretrained_model --gripper"
D="lerobot_env:$S/policy_server.py --checkpoint $OUT/diffusion/checkpoints/last/pretrained_model"
stage eval_diffusion_gripper_train_s ev diffusion_gripper_train_s train 5000 --server "$G"
stage eval_diffusion_train_s ev diffusion_train_s train 5000 --server "$D"
stage eval_diffusion_unseen_s ev diffusion_unseen_s unseen 6000 --server "$D"
stage eval_planner_train_s ev planner_train_s train 5000 --planner
stage eval_planner_unseen_s ev planner_unseen_s unseen 6000 --planner
