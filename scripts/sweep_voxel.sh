#!/usr/bin/env bash
# Part 6: vary mapping.voxel_size, everything else as in config/kitti.yaml.
# Repeats are interleaved so that a slow phase of the computer hits all sizes.
set -eo pipefail
cd "$(dirname "$0")/.."
seq=${1:-04}; sizes=${SIZES:-"0.25 0.5 1.0 1.5 2.0"}; repeats=${REPEATS:-3}
for r in $(seq "$repeats"); do
  for v in $sizes; do
    echo "== voxel $v m, repeat $r"
    scripts/run.sh "$seq" "voxel_${v}_r$r" "mapping.voxel_size:=$v" | tail -1
  done
done
python3 scripts/evaluate.py "$seq" results/$seq/voxel_*_r*.tum --csv "results/$seq/voxel_sweep.csv"
