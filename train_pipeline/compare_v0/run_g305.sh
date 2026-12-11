#!/usr/bin/env bash
# Wrist camera swapped for an Orbbec Gemini 305 (RGB-D) in the sim (2026-12-11, user: "try swapping the camera for it in
# sim, collect data overnight, train on our best policy and test"). NOT STARTED: run after run_replan.sh and the act_pc_md tests.
#   1. record 260 planner demos exactly as v0base_milk_dr (run_base.sh: same seed / jitter / DR), wrist = Gemini 305
#      (MM_WRIST_CAM=g305: 640 x 400, 94 x 68 deg colour, depth 88 x 65 deg, 0.04 - 1 m) + its depth and pose per frame
#   2. convert: scene cloud + wrist cloud (512 points, Gemini 305 passive-stereo noise) + wrist colour
#   3. train POLICY_ARGS (default: act_pc + wrist cloud; set to the act_pc_md drop settings if that wins)
#   4. rigorous tests (run_rigorous.sh's 7 tests, seed 4000, paired with the earlier models), N_ACTION_STEPS per the re-plan result
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
P=$PWD/train_pipeline; OUT=$P/outputs/compare_v0
LR=/home/evan/miniconda3/envs/lerobot_env/bin
IS=/home/evan/miniconda3/envs/env_isaaclab/bin/python
RAW=v0base_milk_g305
POLICY_ARGS=${POLICY_ARGS:-}
N_ACTION_STEPS=${N_ACTION_STEPS:-100}
export MM_WRIST_CAM=g305
mkdir -p "$OUT/stages" "$OUT/logs"
stage() {
  local name=$1; shift
  if [[ -e "$OUT/stages/$name.done" ]]; then echo "[skip] $name"; return 0; fi
  echo "[$(date +%F' '%T)] start $name"
  if "$@" > "$OUT/logs/$name.log" 2>&1; then touch "$OUT/stages/$name.done"
    echo "[$(date +%F' '%T)] done  $name $(grep -o 'success [0-9]*/[0-9]*' "$OUT/logs/$name.log" | tail -1)"
  else echo "[$(date +%F' '%T)] FAILED $name (see logs/$name.log)"; return 1; fi
}
while pgrep -f '^[^ ]*python[^ ]* .*(pick_to_tote|lidar_view_mono|eval_cmp\.py|isaac_view\.py|record_sim\.py)' > /dev/null; do sleep 60; done
echo "[$(date +%F' '%T)] no sim running: starting"
rec() { OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/record/record_sim.py" --scene v0 --v0_layout compare \
  --stations shelf_b1_milk_b01 --episodes 260 --name $RAW --lift_out --dr --depth --product_xy 0.03 --product_yaw 15 \
  --base_xy 0.05 --base_yaw 5 --seed 2; }
conv() { rm -rf "$P/data/lerobot/v0base_pc_g305"; PATH=$LR:$PATH python "$P/convert/to_lerobot.py" --raw $RAW --out v0base_pc_g305 \
  --pointcloud --wrist_pointcloud --depth_noise --cameras wrist; }
act() { PATH=$LR:$PATH POLICY=act_pc DATASET=v0base_pc_g305 JOB=compare_v0/act_pc_g305 STEPS=40000 SAVE_FREQ=10000 BATCH_SIZE=32 \
  bash "$P/train/train_act.sh" $POLICY_ARGS; }
stage rec_g305 rec || exit 1
stage conv_g305 conv || exit 1
stage train_act_pc_g305 act || exit 1
LRS=lerobot_env:train_pipeline/compare_v0/lerobot_server.py
CK=$OUT/act_pc_g305/checkpoints/last/pretrained_model
BASE="--trials 50 --seed 4000 --base_xy 0.05 --base_yaw 5 --depth_noise --mode full"
ev() { local name=$1; shift; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" \
  --name "$name" $BASE --server "$LRS --checkpoint $CK --n_action_steps $N_ACTION_STEPS" "$@"; }
CLUT="--layout compare_clutter"; CAM="--cam_err 0.01,1.5"; PUSH="--push 0.025,1.0"; REAL="--latency 2 --joint_offset 1.0,2"
FAR="--product_xy 0.05 --product_yaw 25 --base_xy 0.08 --base_yaw 8"
for t in base clutter camerr push realrobot far all; do
  case $t in
    base) X="";; clutter) X=$CLUT;; camerr) X=$CAM;; push) X=$PUSH;; realrobot) X=$REAL;; far) X=$FAR;;
    all) X="$CLUT $CAM $PUSH $REAL";;
  esac
  stage rig_${t}_act_pc_g305 ev rig_${t}_act_pc_g305 $X
done
echo "[$(date +%F' '%T)] all done"
