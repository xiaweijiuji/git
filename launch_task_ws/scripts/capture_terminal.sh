#!/usr/bin/env bash
# 重新生成 docs/screenshots/*.png：Xvfb 虚拟屏幕 + 真实 xterm + scrot 截屏 + 自动裁黑边。
# 用法：bash scripts/capture_terminal.sh
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$ROOT/docs/screenshots"
SCN=/tmp/scn_capture_$$.sh
mkdir -p "$OUT"

crop () {
  python3 - "$1" <<'PY'
import sys
from PIL import Image, ImageChops
path = sys.argv[1]
im = Image.open(path).convert("RGB")
bbox = ImageChops.difference(im, Image.new("RGB", im.size, (0, 0, 0))).getbbox()
if bbox:
    pad = 2
    l, t, r, b = bbox
    im.crop((max(0, l - pad), max(0, t - pad),
             min(im.width, r + pad), min(im.height, b + pad))).save(path)
print("cropped", path)
PY
}

cleanup_strays () {
  pkill -f 'demo_nodes_cpp/talker'   >/dev/null 2>&1
  pkill -f 'demo_nodes_cpp/listener' >/dev/null 2>&1
  pkill -f 'demo_monitor/monitor'    >/dev/null 2>&1
}

shot () {
  local name="$1" wait_s="$2" rows="$3"
  local png="$OUT/$name.png"
  # 只重拍某一张：ONLY=03 bash scripts/capture_terminal.sh
  if [ -n "${ONLY:-}" ] && [[ "$name" != "$ONLY"* ]]; then
    return 0
  fi
  rm -f "$png"
  xvfb-run -a -s "-screen 0 1700x1250x24" bash -c "
    xterm -geometry 190x${rows}+0+0 -fa 'DejaVu Sans Mono' -fs 10 \
          -bg '#0f1318' -fg '#dfe6ee' -hold -e bash '$SCN' &
    sleep $wait_s
    scrot -o '$png' >/dev/null 2>&1
    sleep 0.5
    pkill -f 'xterm -geometry' >/dev/null 2>&1
  "
  cleanup_strays
  crop "$png"
  echo "wrote $png"
}

# 每个场景是一段独立的 bash 脚本，交给 xterm 执行；heredoc 不加引号，
# 让 $ROOT/$HEADER 在生成时展开，而 \$? / \$! 这类要留到运行时才求值。
HEADER="source /opt/ros/humble/setup.bash
source \$HOME/launch_task_ws/install/setup.bash
cd \"$ROOT\"
"

# 构建场景专用：只 source ROS 本体，不把旧 install/ 放进环境，否则 colcon 会刷
# 一堆 "path ... doesn't exist" 警告。
HEADER_ROS="source /opt/ros/humble/setup.bash
cd \"$ROOT\"
"

# 01 编译
cat > "$SCN" <<EOF
$HEADER_ROS
rm -rf build install log
echo "\\\$ colcon build --symlink-install --allow-overriding demo_nodes_cpp"
colcon build --symlink-install --allow-overriding demo_nodes_cpp
echo
echo "[exit code: \$?]"
EOF
shot 01_colcon_build 45 18

# 02 basic
cat > "$SCN" <<EOF
$HEADER
echo "\\\$ ros2 launch demo_bringup basic.launch.py"
timeout --preserve-status 14 ros2 launch demo_bringup basic.launch.py
echo
echo "[killed by timeout: listener has no self-exit, so basic.launch.py keeps running]"
EOF
shot 02_basic 24 34

# 03 chain
cat > "$SCN" <<EOF
$HEADER
echo "\\\$ ros2 launch demo_bringup chain.launch.py"
ros2 launch demo_bringup chain.launch.py
echo
echo "[launch finished by itself, exit code: \$?]"
EOF
shot 03_chain 34 56

# 04 chain use_logger:=false
cat > "$SCN" <<EOF
$HEADER
echo "\\\$ ros2 launch demo_bringup chain.launch.py use_logger:=false"
ros2 launch demo_bringup chain.launch.py use_logger:=false
echo
echo "[no monitor started, launch still finished by itself, exit code: \$?]"
EOF
shot 04_chain_no_logger 26 34

# 05 namespaced + node list
cat > "$SCN" <<EOF
$HEADER
echo "\\\$ ros2 launch demo_bringup namespaced.launch.py &"
ros2 launch demo_bringup namespaced.launch.py > /tmp/ns_shot.log 2>&1 &
LP=\$!
sleep 4
echo
echo "\\\$ ros2 node list"
ros2 node list
echo
echo "\\\$ ros2 topic list | grep chatter"
ros2 topic list | grep chatter
wait \$LP
echo
echo "--- launch tail ---"
grep -E 'launch.user|process has finished' /tmp/ns_shot.log | tail -4
EOF
shot 05_namespace 20 18

# 06 stack + monitor_log.txt
cat > "$SCN" <<EOF
$HEADER
rm -f monitor_log.txt
echo "\\\$ ros2 launch demo_bringup stack.launch.py"
ros2 launch demo_bringup stack.launch.py
echo
echo "\\\$ cat monitor_log.txt"
cat monitor_log.txt
echo
echo "[launch finished by itself, exit code: \$?]"
EOF
shot 06_stack_and_log 40 72

rm -f "$SCN"
ls -la "$OUT"
