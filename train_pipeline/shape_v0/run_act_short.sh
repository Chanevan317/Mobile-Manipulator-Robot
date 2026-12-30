#!/usr/bin/env bash
# ACT with shorter executed chunks, SAME model (chunk 100 trained), only n_action_steps changed at test time:
# 100 (baseline, re-tested on the steady scenes), 25 and 10. First resumes the gripper-mask tests that crashed. Steady scenes (eval.py default since 2026-12-30).
#   bash train_pipeline/shape_v0/run_act_short.sh     (waits for run_steady.sh; stages in outputs/shape_v0/stages/)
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
while pgrep -f "run_gripper.sh|run_steady.sh" > /dev/null; do sleep 60; done   # one Isaac test at a time
ev() { local name=$1 split=$2 seed=$3; shift 3
  OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS $S/eval.py --name "$name" --split $split --trials 50 --seed $seed "$@"; }
# gripper-mask tests that crashed on the empty-gripper bug (fixed 2026-12-30 22:40): resume from the last saved trial
G="lerobot_env:$S/policy_server.py --checkpoint $OUT/diffusion_gripper/checkpoints/last/pretrained_model --gripper"
resume() { local name=$1 split=$2 seed=$3; shift 3
  local n; n=$(python3 -c "import json,sys; print(len(json.load(open(sys.argv[1]))['trials']))" "$OUT/eval/$name/results.json" 2>/dev/null || echo 0)
  ev "$name" "$split" "$seed" --first "$n" "$@"; }
stage eval_diffusion_gripper_unseen resume diffusion_gripper_unseen unseen 6000 --server "$G"
stage eval_diffusion_gripper16_train resume diffusion_gripper16_train train 5000 --server "$G --n_action_steps 16"
stage eval_diffusion_gripper16_unseen resume diffusion_gripper16_unseen unseen 6000 --server "$G --n_action_steps 16"
A="lerobot_env:$S/policy_server.py --checkpoint $OUT/act/checkpoints/last/pretrained_model"
stage eval_act_train_s   ev act_train_s   train  5000 --server "$A"
stage eval_act25_train_s ev act25_train_s train  5000 --server "$A --n_action_steps 25"
stage eval_act10_train_s ev act10_train_s train  5000 --server "$A --n_action_steps 10"
stage eval_act_unseen_s  ev act_unseen_s  unseen 6000 --server "$A"
stage eval_act25_unseen_s ev act25_unseen_s unseen 6000 --server "$A --n_action_steps 25"
stage eval_act10_unseen_s ev act10_unseen_s unseen 6000 --server "$A --n_action_steps 10"
