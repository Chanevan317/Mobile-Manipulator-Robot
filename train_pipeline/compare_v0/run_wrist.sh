#!/usr/bin/env bash
# Wrist camera only (2026-12-14, user: "I am going to test act on the wrist cam only"): how much does plain ACT lose
# without the scene camera? Same 260 demos and settings as act_base_nodepth (round 5), only the wrist picture + joints.
#   1. a wrist-only view of v0base_full (links to its data + wrist videos, metadata without the scene / depth pictures)
#   2. train act_wrist (40k steps, batch 32, chunk 100: as act_base_nodepth)            <- no Isaac needed
#   3. rigorous tests (run_rigorous.sh's, seed 4000, 50 trials) for act_wrist AND act_base_nodepth (never run there),
#      so both pair with act_pc. 'camerr' is left out: the colour-only models never get the scene camera's pose.
# TRAIN_ONLY=1 stops after step 2. Stages leave outputs/compare_v0/stages/<name>.done (run again to continue after a stop).
# Pause / go on: kill -STOP -<pgid> / kill -CONT -<pgid>. Only one model: MODELS="act_wrist" ./run_wrist.sh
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
  if "$@" > "$OUT/logs/$name.log" 2>&1; then touch "$OUT/stages/$name.done"
    echo "[$(date +%F' '%T)] done  $name $(grep -o 'success [0-9]*/[0-9]*' "$OUT/logs/$name.log" | tail -1)"
  else echo "[$(date +%F' '%T)] FAILED $name (see logs/$name.log)"; return 1; fi
}

wrist_view() {
  local S=$P/data/lerobot/v0base_full D=$P/data/lerobot/v0base_wrist
  [[ -d "$S/meta" ]] || { echo "no $S"; return 1; }
  rm -rf "$D"; mkdir -p "$D/meta" "$D/videos"
  ln -s ../v0base_full/data "$D/data"
  ln -s ../../v0base_full/videos/observation.images.wrist "$D/videos/"
  cp -r "$S/meta/episodes" "$S/meta/tasks.parquet" "$D/meta/"
  python3 - "$S" "$D" <<'PY'
import json, sys
s, d = sys.argv[1:]
for f in ('info.json', 'stats.json'):
    j = json.load(open(f'{s}/meta/{f}'))
    for k in ('observation.images.scene', 'observation.images.scene_depth'):
        (j['features'] if f == 'info.json' else j).pop(k, None)
    json.dump(j, open(f'{d}/meta/{f}', 'w'), indent=4)
print('cameras left:', [k for k in json.load(open(f'{d}/meta/info.json'))['features'] if 'images' in k])
PY
}
act() { PATH=$LR:$PATH DATASET=v0base_wrist JOB=compare_v0/act_wrist STEPS=40000 SAVE_FREQ=10000 BATCH_SIZE=32 \
  bash "$P/train/train_act.sh"; }

stage view_wrist wrist_view || exit 1
stage train_act_wrist act || exit 1
[[ "${TRAIN_ONLY:-0}" == "1" ]] && { echo "[$(date +%F' '%T)] trained (TRAIN_ONLY=1): tests not run"; exit 0; }

while pgrep -f '^[^ ]*python[^ ]* .*(pick_to_tote|lidar_view_mono|eval_cmp\.py|isaac_view\.py|record_sim\.py)' > /dev/null; do sleep 60; done
echo "[$(date +%F' '%T)] no sim running: starting the tests"
LRS=lerobot_env:train_pipeline/compare_v0/lerobot_server.py
ck() { echo "$OUT/$1/checkpoints/last/pretrained_model"; }
BASE="--trials 50 --seed 4000 --base_xy 0.05 --base_yaw 5 --depth_noise --mode full"
ev() { local name=$1 m=$2; shift 2; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" \
  --name "$name" $BASE --server "$LRS --checkpoint $(ck $m)" "$@"; }
CLUT="--layout compare_clutter"; CAM="--cam_err 0.01,1.5"; PUSH="--push 0.025,1.0"; REAL="--latency 2 --joint_offset 1.0,2"
FAR="--product_xy 0.05 --product_yaw 25 --base_xy 0.08 --base_yaw 8"

for t in base clutter push realrobot far all; do
  case $t in
    base) X="";; clutter) X=$CLUT;; push) X=$PUSH;; realrobot) X=$REAL;; far) X=$FAR;;
    all) X="$CLUT $CAM $PUSH $REAL";;
  esac
  for m in ${MODELS:-act_wrist act_base_nodepth}; do
    stage rig_${t}_$m ev rig_${t}_$m $m $X
  done
done
echo "[$(date +%F' '%T)] all done"
