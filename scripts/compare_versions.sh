#!/usr/bin/env bash
# Part 3.4: run the authors' own Python pipeline, in several releases, on the
# same scans. Expects one virtual environment per release: data/kiss_<version>.
cd "$(dirname "$0")/.."; seq=${1:-04}
mkdir -p "results/$seq/versions"
for v in ${VERSIONS:-0.0.3 0.0.13 0.2.10 0.4.0 1.0.0 1.1.0 1.2.0 1.2.2 1.3.0}; do
  echo "== kiss-icp $v (Python pipeline)"
  rm -rf "data/out_$v"
  kiss_icp_out_dir="$PWD/data/out_$v" KISS_ICP_OUT_DIR="$PWD/data/out_$v" MPLBACKEND=Agg \
    "data/kiss_$v/bin/kiss_icp_pipeline" --dataloader kitti --sequence "$((10#$seq))" data \
    > "results/$seq/versions/$v.txt" 2>&1
  sed 's/\x1b\[[0-9;]*m//g' "results/$seq/versions/$v.txt" | tr '\r' '\n' | grep -aE "Error|error|ATE|APE|RPE|Freq|Runtime" | head -8
done
