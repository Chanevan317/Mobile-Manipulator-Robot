#!/usr/bin/env bash
# Depth-aware ACT variants (2026-12-07, user: "build both now"; train + test only if the moved-robot test leaves room).
#   act_rgbd: scene colour + depth as one 4-channel picture (+ wrist), on data/lerobot/v0base_full
#   act_pc:   scene as a point cloud in the robot base frame (+ wrist), on data/lerobot/v0base_pc
# Depth noise on, as in run_base.sh. Starts its point-cloud conversion as soon as run_base.sh has converted the demos, then waits for run_base.sh to end.
# Decision: train + test only if ACT with or without depth scored below 28 / 30 on the moved-robot test (if both are
# at 28+ the test can't separate depth methods: then stop and report instead of spending ~6 GPU hours).
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
P=$PWD/train_pipeline; OUT=$P/outputs/compare_v0
LR=/home/evan/miniconda3/envs/lerobot_env/bin
IS=/home/evan/miniconda3/envs/env_isaaclab/bin/python
stage() {
  local name=$1; shift
  if [[ -e "$OUT/stages/$name.done" ]]; then echo "[skip] $name"; return 0; fi
  echo "[$(date +%F' '%T)] start $name"
  if "$@" > "$OUT/logs/$name.log" 2>&1; then touch "$OUT/stages/$name.done"; echo "[$(date +%F' '%T)] done  $name"
  else echo "[$(date +%F' '%T)] FAILED $name (see logs/$name.log)"; return 1; fi
}
until [[ -e "$OUT/stages/conv_base.done" ]]; do sleep 120; done
conv_pc() { rm -rf "$P/data/lerobot/v0base_pc"; PATH=$LR:$PATH python "$P/convert/to_lerobot.py" --raw v0base_milk_dr --out v0base_pc --pointcloud --cameras wrist --depth_noise; }
stage conv_base_pc conv_pc || exit 1
until grep -q "all done" "$OUT/logs/run_base.log"; do
  pgrep -f run_base.sh > /dev/null || { echo "run_base.sh stopped without finishing"; exit 1; }
  sleep 300
done
s() { python3 -c "import json;print(json.load(open('$OUT/eval/$1/results.json'))['summary']['success'])"; }
a=$(s base_act_base); b=$(s base_act_base_nodepth)
echo "moved-robot test: ACT with depth $a / 30, without depth $b / 30"
if (( a >= 28 && b >= 28 )); then echo "both 28+ : the test can't separate depth methods; variants NOT trained"; exit 0; fi
act() { PATH=$LR:$PATH POLICY=$1 DATASET=$2 JOB=compare_v0/$3 STEPS=40000 SAVE_FREQ=10000 BATCH_SIZE=32 bash "$P/train/train_act.sh"; }
LRS=lerobot_env:train_pipeline/compare_v0/lerobot_server.py
ev() { local name=$1; shift; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" --name "$name" \
  --trials 30 --base_xy 0.05 --base_yaw 5 --depth_noise "$@"; }
stage train_act_rgbd act act_rgbd v0base_full act_rgbd || exit 1
stage train_act_pc act act_pc v0base_pc act_pc || exit 1
stage eval_base_act_rgbd ev base_act_rgbd --mode full --server "$LRS --checkpoint $OUT/act_rgbd/checkpoints/last/pretrained_model"
stage eval_base_act_pc   ev base_act_pc   --mode full --server "$LRS --checkpoint $OUT/act_pc/checkpoints/last/pretrained_model"
for n in base_act_base base_act_base_nodepth base_act_rgbd base_act_pc; do echo "$n: $(s $n) / 30"; done
echo "[$(date +%F' '%T)] all done"
