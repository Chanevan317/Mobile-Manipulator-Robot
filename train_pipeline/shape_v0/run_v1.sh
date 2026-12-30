#!/usr/bin/env bash
# "All changes" Diffusion (after run_gripper.sh): 400 old demos + 600 new ones recorded with --dart (pushes during the
# approach, clean recorded action) and --slow 2 (last 2.5 cm twice as slow); pictures with the gripper drawn in AND
# channel 1 = depth around the jaws (--tcp). Same Diffusion settings, 100k steps (2.5 x the data). Same 100 test trials.
#   bash train_pipeline/shape_v0/run_v1.sh
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
S=train_pipeline/shape_v0; OUT=outputs/shape_v0; E=~/miniconda3/envs
LR=$E/lerobot_env/bin/python; IS=$E/env_isaaclab/bin/python
DS=train_pipeline/data/lerobot/shape_v1
mkdir -p "$OUT/stages" "$OUT/logs"
stage() {
  local name=$1; shift
  if [[ -e "$OUT/stages/$name.done" ]]; then echo "[skip] $name"; return 0; fi
  echo "[$(date +%F' '%T)] start $name"
  if "$@" > "$OUT/logs/$name.log" 2>&1; then touch "$OUT/stages/$name.done"
    echo "[$(date +%F' '%T)] done  $name $(grep -o 'success [0-9]*/[0-9]*' "$OUT/logs/$name.log" | tail -1)"
  else echo "[$(date +%F' '%T)] FAILED $name (see $OUT/logs/$name.log)"; return 1; fi
}
rec() { OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS $S/record.py --episodes 600 --name shape_v1 --seed 2 --dart --slow 2; }
stage record_v1 rec || exit 1
# wait for the gripper-only run (GPU: one training / one Isaac at a time)
while pgrep -f "run_gripper.sh" > /dev/null; do sleep 120; done
conv() { [[ -d $DS ]] && rm -rf "$DS"; $LR $S/convert.py lerobot --raw shape_v0,shape_v1 --out $DS --gripper --tcp; }
stage convert_v1 conv || exit 1
export PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True
train() { [[ -d $OUT/diffusion_v1 ]] && rm -rf "$OUT/diffusion_v1"
  FAST_COMPILE=0 $LR train_pipeline/train/lerobot_train_fast.py --policy.use_amp=true \
    --dataset.repo_id=local/shape_v1 --dataset.root=$DS --policy.device=cuda \
    --policy.push_to_hub=false --num_workers=6 --seed=1000 --log_freq=200 --wandb.enable=false \
    --output_dir="$OUT/diffusion_v1" --job_name=diffusion_v1 --policy.type=diffusion \
    --policy.resize_shape='[180,320]' --policy.crop_ratio=0.95 --policy.noise_scheduler_type=DDIM --policy.num_inference_steps=10 \
    --batch_size=32 --steps=100000 --save_freq=50000; }
stage train_diffusion_v1 train || exit 1
ev() { local name=$1 split=$2 seed=$3; shift 3
  OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS $S/eval.py --name "$name" --split $split --trials 50 --seed $seed "$@"; }
V="lerobot_env:$S/policy_server.py --checkpoint $OUT/diffusion_v1/checkpoints/last/pretrained_model --gripper --tcp"
stage eval_diffusion_v1_train ev diffusion_v1_train train 5000 --server "$V"
stage eval_diffusion_v1_unseen ev diffusion_v1_unseen unseen 6000 --server "$V"
echo "[$(date +%F' '%T)] all done"
