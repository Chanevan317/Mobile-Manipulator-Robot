#!/usr/bin/env bash
# Shape-only policy test, everything after the recording (record.py --episodes 400 --name shape_v0 --seed 1):
#   convert (LeRobot pictures + DP3 zarr, both with depth noise / mask errors) -> per model: train, then test on
#   50 training-like trials (seed 5000) + 50 unseen-shape trials (seed 6000); planner reference on the same trials.
# Stages leave outputs/shape_v0/stages/<name>.done: run again to continue after a stop. One GPU job at a time.
#   bash train_pipeline/shape_v0/run_all.sh            (waits while record.py is still running)
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
S=train_pipeline/shape_v0; OUT=outputs/shape_v0; E=~/miniconda3/envs
LR=$E/lerobot_env/bin/python; PD=$E/pocketdp3/bin/python; IS=$E/env_isaaclab/bin/python
mkdir -p "$OUT/stages" "$OUT/logs"
stage() {
  local name=$1; shift
  if [[ -e "$OUT/stages/$name.done" ]]; then echo "[skip] $name"; return 0; fi
  echo "[$(date +%F' '%T)] start $name"
  if "$@" > "$OUT/logs/$name.log" 2>&1; then touch "$OUT/stages/$name.done"
    echo "[$(date +%F' '%T)] done  $name $(grep -o 'success [0-9]*/[0-9]*' "$OUT/logs/$name.log" | tail -1)"
  else echo "[$(date +%F' '%T)] FAILED $name (see $OUT/logs/$name.log)"; return 1; fi
}
while pgrep -f "^[^ ]*python[^ ]* $S/record.py" > /dev/null; do sleep 60; done
echo "[$(date +%F' '%T)] recording finished: $(ls train_pipeline/data/raw/shape_v0 | wc -l) episodes"

conv() {   # both converters at once (CPU-bound; the zarr one uses the GPU for point sampling)
  [[ -d train_pipeline/data/lerobot/shape_v0 ]] && rm -rf train_pipeline/data/lerobot/shape_v0
  $LR $S/convert.py lerobot --raw shape_v0 --out train_pipeline/data/lerobot/shape_v0 > "$OUT/logs/convert_lerobot.log" 2>&1 & a=$!
  $PD $S/convert.py zarr --raw shape_v0 --out train_pipeline/data/pc/shape_v0.zarr > "$OUT/logs/convert_zarr.log" 2>&1 & b=$!
  wait $a; ra=$?; wait $b; rb=$?
  tail -1 "$OUT/logs/convert_lerobot.log"; tail -1 "$OUT/logs/convert_zarr.log"
  return $((ra + rb))
}
stage convert conv || exit 1

export PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True
lr_train() { local job=$1; shift
  [[ -d $OUT/$job ]] && rm -rf "$OUT/$job"
  FAST_COMPILE=$([[ $job == diffusion ]] && echo 0 || echo 1) $LR train_pipeline/train/lerobot_train_fast.py --policy.use_amp=true \
    --dataset.repo_id=local/shape_v0 --dataset.root=train_pipeline/data/lerobot/shape_v0 --policy.device=cuda \
    --policy.push_to_hub=false --num_workers=6 --seed=1000 --log_freq=200 --wandb.enable=false \
    --output_dir="$OUT/$job" --job_name=$job "$@"; }
ev() { local name=$1 split=$2 seed=$3; shift 3
  OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS $S/eval.py --name "$name" --split $split --trials 50 --seed $seed "$@"; }
tests() { local m=$1 srv=$2
  stage eval_${m}_train ev ${m}_train train 5000 --server "$srv"
  stage eval_${m}_unseen ev ${m}_unseen unseen 6000 --server "$srv"; }

stage eval_planner_train ev planner_train train 5000 --planner
stage eval_planner_unseen ev planner_unseen unseen 6000 --planner

# PocketDP3: their pocket_dp3.yaml (1.9 M), 40k steps of 128
stage train_pdp3 $PD $S/train_dp3.py --model pocketdp3 --zarr train_pipeline/data/pc/shape_v0.zarr --out $OUT/pdp3 --steps 40000 --batch 128 \
  && tests pdp3 "pocketdp3:$S/policy_server.py --checkpoint $OUT/pdp3/last.ckpt"
# ACT: chunk 100, all executed (as compare_v0), 50k steps of 32
stage train_act lr_train act --policy.type=act --policy.chunk_size=100 --policy.n_action_steps=100 --batch_size=32 --steps=50000 --save_freq=25000 \
  && tests act "lerobot_env:$S/policy_server.py --checkpoint $OUT/act/checkpoints/last/pretrained_model"
# Diffusion Policy (LeRobot): 95 % random crop, DDIM 10 steps at test time, 60k steps of 32 (as compare_v0 dp_color)
stage train_diffusion lr_train diffusion --policy.type=diffusion \
  --policy.resize_shape='[180,320]' --policy.crop_ratio=0.95 --policy.noise_scheduler_type=DDIM --policy.num_inference_steps=10 \
  --batch_size=32 --steps=60000 --save_freq=30000 \
  && tests diffusion "lerobot_env:$S/policy_server.py --checkpoint $OUT/diffusion/checkpoints/last/pretrained_model"
# DP3: their dp3.yaml (UNet 512 / 1024 / 2048, 255 M), bf16, 40k steps of 128
stage train_dp3 $PD $S/train_dp3.py --model dp3 --zarr train_pipeline/data/pc/shape_v0.zarr --out $OUT/dp3 --steps 40000 --batch 128 \
  && tests dp3 "pocketdp3:$S/policy_server.py --checkpoint $OUT/dp3/last.ckpt"

$IS $S/summarize.py | tee $OUT/summary.txt
echo "[$(date +%F' '%T)] all done"
