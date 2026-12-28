#!/usr/bin/env bash
# One run: start KISS-ICP, play a sequence through it, stop it.
#   scripts/run.sh 04 default                       default settings
#   scripts/run.sh 04 voxel_0.5 mapping.voxel_size:=0.5
#   PLAYER_ARGS=--no-correction scripts/run.sh 04 no_correction
set -eo pipefail
seq=$1; name=$2; shift 2
root=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/humble/setup.bash
source "${KISS_WS:-$HOME/ros2_ws}/install/setup.bash"
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTDDS_PROFILE-$root/config/fastdds_shm.xml}"
params=(); for p in "$@"; do params+=(-p "$p"); done
mkdir -p "$root/results/$seq"
"$(ros2 pkg prefix kiss_icp)/lib/kiss_icp/kiss_icp_node" --ros-args \
  -r __node:=kiss_icp_node -r pointcloud_topic:=/velodyne_points \
  --params-file "$root/config/kitti.yaml" -p publish_debug_clouds:=${DEBUG_CLOUDS:-false} \
  "${params[@]}" > "$root/results/$seq/$name.log" 2>&1 &
pid=$!
trap 'kill -INT $pid 2>/dev/null; wait $pid 2>/dev/null || true' EXIT
python3 "$root/scripts/kitti_player.py" "$seq" --out "$root/results/$seq/$name" $PLAYER_ARGS
