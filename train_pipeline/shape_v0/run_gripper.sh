#!/usr/bin/env bash
# Gripper-mask test: the same 400 demos with the gripper drawn into the masks (gripper 255 / target 170 / other 85),
# Diffusion retrained with the exact shape_v0 settings, tested on the same 100 trials. Then both Diffusion models
# executing 16 instead of 32 steps per prediction (free test, no retraining).
#   bash train_pipeline/shape_v0/run_gripper.sh        (stages leave outputs/shape_v0/stages/<name>.done)
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
S=train_pipeline/shape_v0; OUT=outputs/shape_v0; E=~/miniconda3/envs
LR=$E/lerobot_env/bin/python; IS=$E/env_isaaclab/bin/python
DS=train_pipeline/data/lerobot/shape_v0_gripper
mkdir -p "$OUT/stages" "$OUT/logs"
stage() {
  local name=$1; shift
  if [[ -e "$OUT/stages/$name.done" ]]; then echo "[skip] $name"; return 0; fi
  echo "[$(date +%F' '%T)] start $name"
  if "$@" > "$OUT/logs/$name.log" 2>&1; then touch "$OUT/stages/$name.done"
    echo "[$(date +%F' '%T)] done  $name $(grep -o 'success [0-9]*/[0-9]*' "$OUT/logs/$name.log" | tail -1)"
  else echo "[$(date +%F' '%T)] FAILED $name (see $OUT/logs/$name.log)"; return 1; fi
}
conv() { [[ -d $DS ]] && rm -rf "$DS"; $LR $S/convert.py lerobot --raw shape_v0 --out $DS --gripper; }
stage convert_gripper conv || exit 1

export PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True
train() { [[ -d $OUT/diffusion_gripper ]] && rm -rf "$OUT/diffusion_gripper"
  FAST_COMPILE=0 $LR train_pipeline/train/lerobot_train_fast.py --policy.use_amp=true \
    --dataset.repo_id=local/shape_v0_gripper --dataset.root=$DS --policy.device=cuda \
    --policy.push_to_hub=false --num_workers=6 --seed=1000 --log_freq=200 --wandb.enable=false \
    --output_dir="$OUT/diffusion_gripper" --job_name=diffusion_gripper --policy.type=diffusion \
    --policy.resize_shape='[180,320]' --policy.crop_ratio=0.95 --policy.noise_scheduler_type=DDIM --policy.num_inference_steps=10 \
    --batch_size=32 --steps=60000 --save_freq=30000; }
stage train_diffusion_gripper train || exit 1

while pgrep -f "^[^ ]*python[^ ]* $S/record.py" > /dev/null; do sleep 60; done   # one Isaac at a time
ev() { local name=$1 split=$2 seed=$3; shift 3
  OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS $S/eval.py --name "$name" --split $split --trials 50 --seed $seed "$@"; }
G="lerobot_env:$S/policy_server.py --checkpoint $OUT/diffusion_gripper/checkpoints/last/pretrained_model --gripper"
D="lerobot_env:$S/policy_server.py --checkpoint $OUT/diffusion/checkpoints/last/pretrained_model"
stage eval_diffusion_gripper_train ev diffusion_gripper_train train 5000 --server "$G"
stage eval_diffusion_gripper_unseen ev diffusion_gripper_unseen unseen 6000 --server "$G"
stage eval_diffusion_gripper16_train ev diffusion_gripper16_train train 5000 --server "$G --n_action_steps 16"
stage eval_diffusion_gripper16_unseen ev diffusion_gripper16_unseen unseen 6000 --server "$G --n_action_steps 16"
stage eval_diffusion16_train ev diffusion16_train train 5000 --server "$D --n_action_steps 16"
stage eval_diffusion16_unseen ev diffusion16_unseen unseen 6000 --server "$D --n_action_steps 16"
echo "[$(date +%F' '%T)] all done"
