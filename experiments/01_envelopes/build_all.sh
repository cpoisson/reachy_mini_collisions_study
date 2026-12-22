#!/bin/sh
# Builds the tables evaluated in evaluate.py (≈10 min on a 10-core M2 Pro).
set -e
cd "$(dirname "$0")"  # experiments/01_envelopes: scripts and results/ side by side
PY=${PY:-python}
for m in simple mesh; do
  $PY build_table.py --model $m --dims z,roll,pitch,yaw --step 5,5,5,5
  $PY build_table.py --model $m --dims z,roll,pitch,yaw --step 2.5,2.5,2.5,5
  $PY build_table.py --model $m --dims x,z,roll,pitch,yaw --step 8,5,5,5,5
done
# full 6D (x,y coarse) tables
for m in simple mesh; do
  $PY build_table.py --model $m --dims x,y,z,roll,pitch,yaw --step 8,10,5,5,5,5
done
# roll/z/pitch-prioritised 6D table (finer r/p/z, coarser yaw and y)
$PY build_table.py --model mesh --dims x,y,z,roll,pitch,yaw --step 8,20,2.5,2.5,2.5,10
