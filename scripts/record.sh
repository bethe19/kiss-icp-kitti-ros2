#!/usr/bin/env bash
# Record a run on a private virtual display: terminal on the left, RViz on the right.
# Needs Xvfb, xterm and ffmpeg (set FFMPEG, or have them on PATH).
#   scripts/record.sh 04 results/04/recording.mp4
set -eo pipefail
seq=${1:-04}; out=$(realpath -m "${2:-results/$seq/recording.mp4}")
cd "$(dirname "$0")/.."; root=$PWD
export DISPLAY=:77 LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb
export FASTRTPS_DEFAULT_PROFILES_FILE="$root/config/fastdds_shm.xml"
source /opt/ros/humble/setup.bash; source "${KISS_WS:-$HOME/ros2_ws}/install/setup.bash"
pids=()
trap 'kill "${pids[@]}" 2>/dev/null || true' EXIT
Xvfb :77 -screen 0 1920x1080x24 -nolisten tcp $XVFB_ARGS >/dev/null 2>&1 & pids+=($!)
sleep 2
rviz2 -d "$root/config/kitti.rviz" > /tmp/rviz_record.log 2>&1 & pids+=($!)
sleep 8
"${FFMPEG:-ffmpeg}" -y -loglevel error -f x11grab -framerate 15 -video_size 1920x1080 -i :77 \
  -c:v libx264 -preset veryfast -crf 26 -pix_fmt yuv420p "$out" < /dev/null & rec=$!; pids+=($rec)
sleep 1
xterm -geometry 78x62+0+0 -fa "DejaVu Sans Mono" -fs 11 -bg "#141820" -fg "#e8e8e8" -b 12 \
  -e bash "$root/scripts/record_session.sh" "$seq"
kill -INT $rec; wait $rec || true
echo "saved $out"
