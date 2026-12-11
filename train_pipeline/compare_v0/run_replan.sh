#!/usr/bin/env bash
# Re-planning test for act_pc (2026-12-11, user: "go on"): the rigorous 'push' test failed 25-31 / 50 for every model
# because ACT plays its 100-step chunk (3.3 s) without looking again. Same seed / placements as run_rigorous.sh, so
# every trial pairs with rig_<test>_act_pc. --n_action_steps N = predict a new chunk every N steps (N / 30 s).
#   push   N 10, then base N 10 (does re-planning hurt the normal case?), then push N 20
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
P=$PWD/train_pipeline; OUT=$P/outputs/compare_v0
IS=/home/evan/miniconda3/envs/env_isaaclab/bin/python
mkdir -p "$OUT/stages" "$OUT/logs"
stage() {
  local name=$1; shift
  if [[ -e "$OUT/stages/$name.done" ]]; then echo "[skip] $name"; return 0; fi
  echo "[$(date +%F' '%T)] start $name"
  if "$@" > "$OUT/logs/$name.log" 2>&1; then touch "$OUT/stages/$name.done"
    echo "[$(date +%F' '%T)] done  $name $(grep -o 'success [0-9]*/[0-9]*' "$OUT/logs/$name.log" | tail -1)"
  else echo "[$(date +%F' '%T)] FAILED $name (see logs/$name.log)"; return 1; fi
}
while pgrep -f '^[^ ]*python[^ ]* .*(pick_to_tote|lidar_view_mono|eval_cmp\.py|isaac_view\.py)' > /dev/null; do sleep 60; done
echo "[$(date +%F' '%T)] no sim running: starting"
LRS=lerobot_env:train_pipeline/compare_v0/lerobot_server.py
CK=$OUT/act_pc/checkpoints/last/pretrained_model
BASE="--trials 50 --seed 4000 --base_xy 0.05 --base_yaw 5 --depth_noise --mode full"
ev() { local name=$1 n=$2; shift 2; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" \
  --name "$name" $BASE --server "$LRS --checkpoint $CK --n_action_steps $n" "$@"; }
PUSH="--push 0.025,1.0"
stage rig_push_act_pc_r10 ev rig_push_act_pc_r10 10 $PUSH
stage rig_base_act_pc_r10 ev rig_base_act_pc_r10 10
stage rig_push_act_pc_r20 ev rig_push_act_pc_r20 20 $PUSH
echo "[$(date +%F' '%T)] all done"
