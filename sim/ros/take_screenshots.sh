#!/usr/bin/env bash
# Launch the RViz view, grab the RViz window into renders/rviz_<view>.png, then shut down.
#   bash "<repo>/sim/ros/take_screenshots.sh" [overview closeup ...]
source /opt/ros/humble/setup.bash
HERE="$(cd "$(dirname "$0")" && pwd)"
VIEWS="${@:-overview closeup}"
pkill -f rviz2; pkill -f site_viz.py; pkill -f robot_state_publisher; pkill -f static_transform_publisher; sleep 1
for v in $VIEWS; do
  ros2 launch "$HERE/view_site.launch.py" view:=$v > "/tmp/go2_rviz_$v.log" 2>&1 &
  LPID=$!
  WID=""
  for i in $(seq 1 60); do
    sleep 1
    WID=$(xwininfo -root -tree 2>/dev/null | awk '/"rviz2": \("rviz2"/ {split($5, g, "x"); if (g[1] + 0 > 500) print $1}' | tail -1)  # 3D render panel
    [ -n "$WID" ] && break
  done
  sleep ${WAIT:-12}   # let meshes load and render
  if [ -n "$WID" ]; then
    import -window "$WID" "$HERE/../renders/rviz_$v.png" && [ -s "$HERE/../renders/rviz_$v.png" ] && echo "SHOT $v -> renders/rviz_$v.png ($WID)"
  else
    echo "NO RVIZ WINDOW for $v"; tail -20 "/tmp/go2_rviz_$v.log"
  fi
  kill -INT $LPID; sleep 3; pkill -f rviz2; pkill -f site_viz.py; pkill -f robot_state_publisher; pkill -f static_transform_publisher; sleep 1
done
grep -iE "error|warn|fail" /tmp/go2_rviz_*.log | grep -v "QStandardPaths" | head -20
