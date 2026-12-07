#!/usr/bin/env bash
# Robot-position test (2026-12-07, user: "run the harder test with the robot position moved"). Does ACT need depth when
# the robot does not stand at the same spot every time (as after driving up to a shelf)?
#   1. record 260 planner demos with the robot put up to +-5 cm / +-5 deg from its spot (+ milk +-3 cm / +-15 deg, full DR)
#   2. convert (scene + wrist + depth picture); a no-depth view of the same data (links + metadata without depth)
#   3. the OLD models (trained with the robot always at the same spot) on the moved-robot test
#   4. train ACT with / without the depth picture on the new data (same settings as act_full)
#   5. test them; the planner with the camera = reference (which trials can be done at all)
# Test: 30 trials, seed 1000 (the same milk placements as the normal test), robot +-5 cm / +-5 deg.
# Depth noise (2026-12-07, user: "add depth noise to the recordings"): real-camera noise (depth_noise.py) on every depth
# the policies see, in training (to_lerobot --depth_noise) and in the tests (eval_cmp --depth_noise).
# Stages leave outputs/compare_v0/stages/<name>.done (run again to continue after a stop).
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
ROOT=$PWD; P=$ROOT/train_pipeline; OUT=$P/outputs/compare_v0
mkdir -p "$OUT/stages" "$OUT/logs"
LR=/home/evan/miniconda3/envs/lerobot_env/bin
IS=/home/evan/miniconda3/envs/env_isaaclab/bin/python
RAW=v0base_milk_dr
stage() {
  local name=$1; shift
  if [[ -e "$OUT/stages/$name.done" ]]; then echo "[skip] $name"; return 0; fi
  echo "[$(date +%F' '%T)] start $name"
  if "$@" > "$OUT/logs/$name.log" 2>&1; then touch "$OUT/stages/$name.done"; echo "[$(date +%F' '%T)] done  $name"
  else echo "[$(date +%F' '%T)] FAILED $name (see logs/$name.log)"; return 1; fi
}
rec() { OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/record/record_sim.py" --scene v0 --v0_layout compare \
  --stations shelf_b1_milk_b01 --episodes 260 --name $RAW --lift_out --dr --depth --product_xy 0.03 --product_yaw 15 \
  --base_xy 0.05 --base_yaw 5 --seed 2; }
conv() { rm -rf "$P/data/lerobot/v0base_full"; PATH=$LR:$PATH python "$P/convert/to_lerobot.py" --raw $RAW --out v0base_full --depth --depth_noise; }
nodepth_view() {
  local S=$P/data/lerobot/v0base_full D=$P/data/lerobot/v0base_nodepth
  rm -rf "$D"; mkdir -p "$D/meta" "$D/videos"
  ln -s ../v0base_full/data "$D/data"
  ln -s ../../v0base_full/videos/observation.images.scene ../../v0base_full/videos/observation.images.wrist "$D/videos/"
  cp -r "$S/meta/episodes" "$S/meta/tasks.parquet" "$D/meta/"
  python3 - "$S" "$D" <<'PY'
import json, sys
s, d = sys.argv[1:]; K = 'observation.images.scene_depth'
for f in ('info.json', 'stats.json'):
    j = json.load(open(f'{s}/meta/{f}'))
    (j['features'] if f == 'info.json' else j).pop(K, None)
    json.dump(j, open(f'{d}/meta/{f}', 'w'), indent=4)
PY
}
act() { PATH=$LR:$PATH DATASET=$1 JOB=compare_v0/$2 STEPS=40000 SAVE_FREQ=10000 BATCH_SIZE=32 bash "$P/train/train_act.sh"; }
LRS=lerobot_env:train_pipeline/compare_v0/lerobot_server.py
ck() { echo "$OUT/$1/checkpoints/last/pretrained_model"; }
ev() { local name=$1; shift; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" --name "$name" \
  --trials 30 --base_xy 0.05 --base_yaw 5 --depth_noise "$@"; }

stage rec_base rec || exit 1
stage conv_base conv || exit 1
stage view_base_nodepth nodepth_view || exit 1
stage eval_base_planner_camera ev base_planner_camera --mode planner --find camera
stage eval_base_old_act_full    ev base_old_act_full    --mode full --server "$LRS --checkpoint $(ck act_full)"
stage eval_base_old_act_nodepth ev base_old_act_nodepth --mode full --server "$LRS --checkpoint $(ck act_nodepth)"
stage train_act_base act v0base_full act_base || exit 1
stage train_act_base_nodepth act v0base_nodepth act_base_nodepth || exit 1
stage eval_base_act_base         ev base_act_base         --mode full --server "$LRS --checkpoint $(ck act_base)"
stage eval_base_act_base_nodepth ev base_act_base_nodepth --mode full --server "$LRS --checkpoint $(ck act_base_nodepth)"
for n in base_planner_camera base_old_act_full base_old_act_nodepth base_act_base base_act_base_nodepth; do
  echo "$n: $(grep -a 'success [0-9]' "$OUT/logs/eval_$n.log" | tail -1)"; done
echo "[$(date +%F' '%T)] all done"
