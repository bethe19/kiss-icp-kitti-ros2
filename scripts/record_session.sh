#!/usr/bin/env bash
# What is typed and shown in the terminal of the recording.
cd "$(dirname "$0")/.."; seq=$1
say() { printf '\n\033[1;36m# %s\033[0m\n' "$1"; sleep 1.5; }
run() { printf '\033[1;32m$\033[0m %s\n' "$*"; sleep 1; eval "$*"; }
say "KISS-ICP v1.3.0 on KITTI sequence $seq, ROS 2 Humble"
say "Orange: ground truth. Blue: KISS-ICP estimate."
export PLAYER_ARGS="--paths --rate 8" DEBUG_CLOUDS=true
run "scripts/run.sh $seq recorded"
sleep 3
say "Accuracy of the run just recorded"
run "python3 scripts/evaluate.py $seq results/$seq/recorded.tum | tr -s ' ' '\n'"
sleep 5
say "Part 6: a coarse map, voxel size 2.0 m"
run "scripts/run.sh $seq recorded_voxel_2.0 mapping.voxel_size:=2.0"
sleep 2
run "python3 scripts/evaluate.py $seq results/$seq/recorded_voxel_2.0.tum | tr -s ' ' '\n'"
sleep 6
