#!/usr/bin/env bash
# 一键自检：把三道题的验收结果一次跑出来
#
# 用法（先编译好）：
#   cd ~/tf_ws && colcon build --packages-select tf_homework
#   bash ~/tf_ws/src/tf_homework/tools/verify.sh
#
# 会自动起停节点，不会留下 rviz/turtlesim 进程。

set +u

WS="${TF_WS:-$HOME/tf_ws}"
source /opt/ros/humble/setup.bash
if [ -f "$WS/install/setup.bash" ]; then
  source "$WS/install/setup.bash"
else
  echo "找不到 $WS/install/setup.bash，请先 colcon build"
  exit 1
fi

PIDS=()
cleanup() {
  for p in "${PIDS[@]:-}"; do kill "$p" 2>/dev/null; done
  pkill -x rviz2 2>/dev/null
  pkill -f turtlesim_node 2>/dev/null
  sleep 0.5
}
trap cleanup EXIT

echo "=========================================================="
echo " 题目 1：静态广播 base_link -> laser"
echo "=========================================================="
ros2 run tf_homework static_tf_broadcaster > /tmp/vf_static.log 2>&1 &
S_PID=$!; PIDS+=("$S_PID")
sleep 3
echo "--- 广播节点输出 ---"
head -4 /tmp/vf_static.log
echo "--- tf2_echo base_link laser（应看到 0.350 / 0.000 / 0.180，pitch 10°）---"
timeout 8 ros2 run tf2_ros tf2_echo base_link laser 2>/dev/null \
  | grep -E "Translation:|RPY \(degree\)" | head -2

echo
echo "=========================================================="
echo " 题目 3：监听器（每秒打印一次 base_link -> laser）"
echo "=========================================================="
timeout 5 ros2 run tf_homework tf_listener 2>&1 \
  | grep "base_link -> laser" | head -2

echo
echo "=========================================================="
echo " 题目 2：动态广播 world -> turtle1"
echo "=========================================================="
ros2 run turtlesim turtlesim_node > /tmp/vf_turtle.log 2>&1 &
T_PID=$!; PIDS+=("$T_PID")
sleep 4
ros2 run tf_homework dynamic_tf_broadcaster > /tmp/vf_dyn.log 2>&1 &
D_PID=$!; PIDS+=("$D_PID")
sleep 3
echo "--- 让乌龟动起来 ---"
timeout 3 ros2 topic pub -r 10 /turtle1/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.6}, angular: {z: 0.7}}" > /dev/null 2>&1
echo "--- tf2_echo world turtle1（translation 应随乌龟位置变化）---"
timeout 8 ros2 run tf2_ros tf2_echo world turtle1 2>/dev/null \
  | grep -E "Translation:|RPY \(degree\)" | head -4

echo
echo "=========================================================="
echo " TF 树（view_frames）"
echo "=========================================================="
cd /tmp && rm -f frames_*.gv frames_*.pdf
timeout 30 ros2 run tf2_tools view_frames > /tmp/vf_frames.log 2>&1
GV=$(ls -t /tmp/frames_*.gv 2>/dev/null | head -1)
if [ -n "$GV" ]; then
  grep -- '->' "$GV"
  echo "（图：${GV%.gv}.pdf）"
else
  echo "未生成 frames_*.gv，见 /tmp/vf_frames.log"
fi

echo
echo "自检结束。"
