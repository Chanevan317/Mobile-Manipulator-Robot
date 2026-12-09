#!/usr/bin/env bash
# Round 7 (2026-12-09, user: "which policies are worth testing against our top scorer?" -> "start them"): challengers to
# act_pc, all trained on the same 207 moved-robot planner demos (v0base_milk_dr, Gemini 2 depth noise) and tested like
# round 6 (100 trials seed 3000 + hard 30 seed 2000, robot moved +-5 cm / +-5 deg, noise), so trial-by-trial pairs work.
#   dp_color          LeRobot Diffusion Policy, scene + wrist colour (v0base_nodepth)
#   act_pc_xyz        act_pc without the points' colours (x y z only) + wrist colour
#   act_pc_depthonly  act_pc with x y z only and NO wrist picture (the scene's depth is all it sees)
#   dp_pc             Diffusion Policy + act_pc's point-cloud encoder + wrist colour (plugin act_depth, diffusion_pc)
# Waits until no Isaac window / eval runs (pick_to_tote_mono, lidar_view_mono, eval_cmp). Stages leave
# outputs/compare_v0/stages/<name>.done (run again to continue after a stop).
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
while pgrep -f '^[^ ]*python[^ ]* .*(pick_to_tote_mono|lidar_view_mono|eval_cmp\.py|isaac_view\.py)' > /dev/null; do sleep 60; done
echo "[$(date +%F' '%T)] no sim running: starting"

nowrist_view() {   # v0base_pc without the wrist picture: data linked, metadata without observation.images.wrist
  local S=$P/data/lerobot/v0base_pc D=$P/data/lerobot/v0base_pc_nowrist
  rm -rf "$D"; mkdir -p "$D/meta"
  ln -s ../v0base_pc/data "$D/data"; ln -s ../v0base_pc/videos "$D/videos"
  cp -r "$S/meta/episodes" "$S/meta/tasks.parquet" "$D/meta/"
  python3 - "$S" "$D" <<'PY'
import json, sys
s, d = sys.argv[1:]; K = 'observation.images.wrist'
for f in ('info.json', 'stats.json'):
    j = json.load(open(f'{s}/meta/{f}'))
    (j['features'] if f == 'info.json' else j).pop(K, None)
    json.dump(j, open(f'{d}/meta/{f}', 'w'), indent=4)
PY
}
act() { PATH=$LR:$PATH POLICY=$1 DATASET=$2 JOB=compare_v0/$3 STEPS=40000 SAVE_FREQ=10000 BATCH_SIZE=32 bash "$P/train/train_act.sh" "${@:4}"; }
# Diffusion Policy: 2 observation steps, 64-step horizon, 32 executed (LeRobot defaults, ~1 s at 30 fps); pictures
# resized to 180 x 320 + 95 % random crop; DDIM, 10 denoising steps at test time (as PocketDP3); 60k steps, batch 32
dp() { local typ=$1 data=$2 job=$3; shift 3
  CUDA_VISIBLE_DEVICES=0 PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True FAST_COMPILE=0 PATH=$LR:$PATH \
  python "$P/train/lerobot_train_fast.py" --policy.use_amp=true \
    --dataset.repo_id=local/$data --dataset.root="$P/data/lerobot/$data" --policy.type=$typ --policy.device=cuda \
    --policy.push_to_hub=false --policy.resize_shape='[180,320]' --policy.crop_ratio=0.95 \
    --policy.noise_scheduler_type=DDIM --policy.num_inference_steps=10 \
    --batch_size=32 --steps=60000 --save_freq=20000 --log_freq=200 --num_workers=4 --seed=1000 \
    --output_dir="$OUT/$job" --job_name=$job "$@"; }
LRS=lerobot_env:train_pipeline/compare_v0/lerobot_server.py
ck() { echo "$OUT/$1/checkpoints/last/pretrained_model"; }
MOVED="--base_xy 0.05 --base_yaw 5 --depth_noise"
ev() { local name=$1; shift; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" --name "$name" $MOVED "$@"; }
N100="--trials 100 --seed 3000"
HARD="--trials 30 --seed 2000 --product_xy 0.05 --product_yaw 25"

stage view_pc_nowrist nowrist_view || exit 1
stage train_dp_color dp diffusion v0base_nodepth dp_color
stage train_act_pc_xyz act act_pc v0base_pc act_pc_xyz --policy.pc_use_color=false
stage train_act_pc_depthonly act act_pc v0base_pc_nowrist act_pc_depthonly --policy.pc_use_color=false
stage train_dp_pc dp diffusion_pc v0base_pc dp_pc
for m in dp_color act_pc_xyz act_pc_depthonly dp_pc; do
  [[ -e "$OUT/stages/train_$m.done" ]] || continue
  stage eval_n100_$m ev n100_$m $N100 --mode full --server "$LRS --checkpoint $(ck $m)"
  stage eval_hardmoved_$m ev hardmoved_$m $HARD --mode full --server "$LRS --checkpoint $(ck $m)"
done
echo "[$(date +%F' '%T)] all done"
