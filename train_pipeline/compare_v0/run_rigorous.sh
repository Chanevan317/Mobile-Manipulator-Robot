#!/usr/bin/env bash
# Rigorous tests of the three point-cloud ACT models (2026-12-10, user: "perform more complex and rigorous testing on all
# 3 ACT"): act_pc, act_pc_xyz, act_pc_depthonly. No retraining. Every test: 50 trials, robot moved +-5 cm / +-5 deg,
# Gemini 2 depth noise, seed 4000 (the same milk placements in every test except 'far', so each test pairs with 'base').
#   base      as round 6 / 7 (new placements)
#   clutter   a product each side of the milk on its board (shelf_v0 'compare_clutter'; touching one = fail)
#   camerr    scene camera pose given to the policy off by up to 1 cm / 1.5 deg per axis (hand-eye calibration error)
#   push      the milk moved 2.5 cm along the board (+ up to 1.25 cm in / out, +-10 deg) 1 s after the start
#   realrobot actions land 2 control steps (67 ms) late + joint calibration error up to 1 deg (lift 2 mm)
#   far       milk +-5 cm / +-25 deg AND robot +-8 cm / +-8 deg (beyond the training range on both)
#   all       clutter + camerr + push + realrobot together
# Stages leave outputs/compare_v0/stages/<name>.done (run again to continue after a stop). Pause / go on:
# kill -STOP -<pgid> / kill -CONT -<pgid>. Other models: MODELS="act_pc_md" ./run_rigorous.sh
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
ck() { echo "$OUT/$1/checkpoints/last/pretrained_model"; }
BASE="--trials 50 --seed 4000 --base_xy 0.05 --base_yaw 5 --depth_noise --mode full"
ev() { local name=$1 m=$2; shift 2; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" \
  --name "$name" $BASE --server "$LRS --checkpoint $(ck $m)" "$@"; }
CLUT="--layout compare_clutter"; CAM="--cam_err 0.01,1.5"; PUSH="--push 0.025,1.0"; REAL="--latency 2 --joint_offset 1.0,2"
FAR="--product_xy 0.05 --product_yaw 25 --base_xy 0.08 --base_yaw 8"

for t in base clutter camerr push realrobot far all; do
  case $t in
    base) X="";; clutter) X=$CLUT;; camerr) X=$CAM;; push) X=$PUSH;; realrobot) X=$REAL;; far) X=$FAR;;
    all) X="$CLUT $CAM $PUSH $REAL";;
  esac
  for m in ${MODELS:-act_pc act_pc_xyz act_pc_depthonly}; do
    stage rig_${t}_$m ev rig_${t}_$m $m $X
  done
done
echo "[$(date +%F' '%T)] all done"
