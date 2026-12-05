#!/usr/bin/env bash
# Retrain both PocketDP3 models (2026-12-05, after the normalizer fix in train_pdp3.py). From the repo root.
PD=/home/evan/miniconda3/envs/pocketdp3/bin/python
P=train_pipeline
O=$P/outputs/compare_v0
$PD $P/compare_v0/train_pdp3.py --zarr $P/data/pc/v0cmp_full.zarr --out $O/pdp3_full --steps 60000 --batch 128 \
  > $O/logs/train_pdp3_full.log 2>&1 && touch $O/stages/train_pdp3_full.done
$PD $P/compare_v0/train_pdp3.py --zarr $P/data/pc/v0cmp_handover.zarr --out $O/pdp3_hand --steps 60000 --batch 128 \
  > $O/logs/train_pdp3_hand.log 2>&1 && touch $O/stages/train_pdp3_hand.done
