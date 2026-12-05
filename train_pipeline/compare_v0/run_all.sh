#!/usr/bin/env bash
# Policy comparison on scene_v0 (2026-12-04): convert -> train -> evaluate, every approach, one stage after another.
#
#   bash train_pipeline/compare_v0/run_all.sh            # from the repo root; run it again to continue after a stop
#
# Each finished stage leaves outputs/compare_v0/stages/<name>.done and is skipped next time (delete the file to redo
# it). Logs: outputs/compare_v0/logs/<name>.log. Data: the 200+ planner demos in data/raw/v0cmp_milk_dr (record_sim.py
# --scene v0 --v0_layout compare --lift_out --depth --dr).
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
ROOT=$PWD
P=$ROOT/train_pipeline
OUT=$P/outputs/compare_v0
mkdir -p "$OUT/stages" "$OUT/logs"
CONDA=/home/evan/miniconda3/envs
LR=$CONDA/lerobot_env/bin
PD=$CONDA/pocketdp3/bin/python
IS=$CONDA/env_isaaclab/bin/python
RAW=v0cmp_milk_dr

stage() {   # stage <name> <command...>
  local name=$1; shift
  if [[ -e "$OUT/stages/$name.done" ]]; then echo "[skip] $name"; return 0; fi
  echo "[$(date +%F' '%T)] start $name"
  if "$@" > "$OUT/logs/$name.log" 2>&1; then
    touch "$OUT/stages/$name.done"; echo "[$(date +%F' '%T)] done  $name"
  else
    echo "[$(date +%F' '%T)] FAILED $name (see logs/$name.log)"; return 1
  fi
}

# ---- 1. convert (LeRobot: scene + wrist + depth picture; zarr: point clouds), all in parallel
conv_lr_full() { rm -rf "$P/data/lerobot/v0cmp_full"; PATH=$LR:$PATH python "$P/convert/to_lerobot.py" --raw $RAW --out v0cmp_full --depth; }
conv_lr_hand() { rm -rf "$P/data/lerobot/v0cmp_handover"; PATH=$LR:$PATH python "$P/convert/to_lerobot.py" --raw $RAW --out v0cmp_handover --depth --from_handover; }
conv_pc() { $PD "$P/compare_v0/to_pointcloud_zarr.py" --raw $RAW --out "$P/data/pc/v0cmp_full.zarr" --handover_out "$P/data/pc/v0cmp_handover.zarr"; }
stage conv_lr_full conv_lr_full & a=$!
stage conv_lr_hand conv_lr_hand & b=$!
stage conv_pc conv_pc & c=$!
wait $a $b $c
for s in conv_lr_full conv_lr_hand conv_pc; do [[ -e "$OUT/stages/$s.done" ]] || exit 1; done

# ---- 2. train ACT (full, handover) with PocketDP3 (full, handover) alongside (small model, ~2 GB)
act() { PATH=$LR:$PATH DATASET=$1 JOB=compare_v0/$2 STEPS=40000 SAVE_FREQ=10000 BATCH_SIZE=32 bash "$P/train/train_act.sh"; }
pdp3() { $PD "$P/compare_v0/train_pdp3.py" --zarr "$P/data/pc/$1.zarr" --out "$OUT/$2" --steps 60000 --batch 128; }
( stage train_pdp3_full pdp3 v0cmp_full pdp3_full; stage train_pdp3_hand pdp3 v0cmp_handover pdp3_hand ) & d=$!
stage train_act_full act v0cmp_full act_full
stage train_act_hand act v0cmp_handover act_hand
wait $d

# ---- 3. evaluate: 30 unseen trials each (seed 1000), the same trials for every approach
ev() { local name=$1; shift; OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 $IS "$P/compare_v0/eval_cmp.py" --name "$name" --trials 30 "$@"; }
LRS=lerobot_env:train_pipeline/compare_v0/lerobot_server.py
PDS=pocketdp3:train_pipeline/compare_v0/pdp3_server.py
stage eval_planner_truth  ev planner_truth  --mode planner --find truth
stage eval_planner_camera ev planner_camera --mode planner --find camera
stage eval_act_full  ev act_full  --mode full --server "$LRS --checkpoint $OUT/act_full/checkpoints/last/pretrained_model"
stage eval_ik_act    ev ik_act    --mode ik   --server "$LRS --checkpoint $OUT/act_hand/checkpoints/last/pretrained_model"
stage eval_pdp3_full ev pdp3_full --mode full --server "$PDS --checkpoint $OUT/pdp3_full/last.ckpt"
stage eval_ik_pdp3   ev ik_pdp3   --mode ik   --server "$PDS --checkpoint $OUT/pdp3_hand/last.ckpt"

# ---- 4. SmolVLA (fine-tuned from lerobot/smolvla_base; its 3 camera slots = scene, wrist, depth picture), then eval
smolvla() {
  cd "$P" && PATH=$LR:$PATH PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True lerobot-train \
    --policy.path=lerobot/smolvla_base --dataset.repo_id=local/v0cmp_full --dataset.root=data/lerobot/v0cmp_full \
    --batch_size=32 --steps=20000 --save_freq=5000 --log_freq=200 --num_workers=6 --policy.device=cuda \
    --policy.push_to_hub=false --output_dir=outputs/compare_v0/smolvla_full --job_name=smolvla_full --wandb.enable=false \
    --rename_map='{"observation.images.scene": "observation.images.camera1", "observation.images.wrist": "observation.images.camera2", "observation.images.scene_depth": "observation.images.camera3"}'
}
stage train_smolvla smolvla
stage eval_smolvla ev smolvla_full --mode full --server "$LRS --checkpoint $OUT/smolvla_full/checkpoints/last/pretrained_model"
echo "[$(date +%F' '%T)] all stages done"
