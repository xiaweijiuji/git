#!/usr/bin/env bash
# 一键回归：跑四个场景，用"日志里必须有/必须没有的字符串"判断行为是否正确。
# 用法：bash scripts/verify_all.sh   （失败返回 1）
set -o pipefail   # 不用 set -u：ROS 的 setup.bash 会碰到未定义变量

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$ROOT/install/setup.bash"
cd "$ROOT"

FAIL=0
ok ()  { echo "  PASS  $1"; }
bad () { echo "  FAIL  $1"; FAIL=1; }

expect () {  # expect <logfile> <regex> <描述>
  if grep -qE "$2" "$1"; then ok "$3"; else bad "$3"; fi
}
reject () {  # reject <logfile> <regex> <描述>
  if grep -qE "$2" "$1"; then bad "$3"; else ok "$3"; fi
}

echo "== 1) chain.launch.py =="
timeout 40 ros2 launch demo_bringup chain.launch.py > /tmp/v_chain.log 2>&1
rc=$?
echo "  exit code: $rc (期望 0)"
[ "$rc" -eq 0 ] && ok "chain 自行结束且退出码 0" || bad "chain 退出码 $rc"
expect /tmp/v_chain.log 'published 10 messages'            'talker 发满 10 条'
expect /tmp/v_chain.log 'talker exited \(10 messages sent\)' 'talker 退出触发事件'
expect /tmp/v_chain.log 'listener received SIGINT from launch' 'listener 被 launch 关闭'
expect /tmp/v_chain.log 'starting monitor now'              '事件链启动 monitor'
expect /tmp/v_chain.log 'monitor\] shutting down gracefully' 'monitor 优雅关闭'
expect /tmp/v_chain.log 'shutting down the whole launch'    'monitor 退出触发 Shutdown'
expect /tmp/v_chain.log 'process has finished cleanly'      '进程正常退出（returncode 0）'

echo "== 2) chain use_logger:=false =="
timeout 40 ros2 launch demo_bringup chain.launch.py use_logger:=false > /tmp/v_nolog.log 2>&1
rc=$?
echo "  exit code: $rc (期望 0)"
[ "$rc" -eq 0 ] && ok "use_logger:=false 也自行结束" || bad "use_logger:=false 退出码 $rc"
reject /tmp/v_nolog.log 'monitor\] started'                 'use_logger:=false 不启动 monitor'
expect /tmp/v_nolog.log 'skipping monitor'                  '走兜底收尾分支'
expect /tmp/v_nolog.log 'listener received SIGINT from launch' 'listener 仍被关闭'

echo "== 3) stack.launch.py：monitor 自退 + 落盘 =="
rm -f monitor_log.txt
timeout 60 ros2 launch demo_bringup stack.launch.py > /tmp/v_stack.log 2>&1
rc=$?
echo "  exit code: $rc (期望 0)"
[ "$rc" -eq 0 ] && ok "stack 自行结束且退出码 0" || bad "stack 退出码 $rc"
expect /tmp/v_stack.log 'exit policy: 15 s lifetime'                       'banner 里写明了退出策略'
expect /tmp/v_stack.log 'shutting down gracefully \(15 s lifetime reached, 10 messages logged\)' 'monitor 到 15 s 自己退出且记满 10 条'
expect /tmp/v_stack.log 'monitor-3\]: process has finished cleanly'        'monitor 退出码 0（OnProcessExit 能触发）'
[ "$(wc -l < monitor_log.txt 2>/dev/null || echo 0)" -eq 10 ] \
  && ok "monitor_log.txt 恰好 10 行" || bad "monitor_log.txt 行数不对"
grep -q "msg#9: 'hello 9'" monitor_log.txt 2>/dev/null \
  && ok "最后一行是 hello 9" || bad "最后一行的内容不对"

echo "== 4) namespaced.launch.py =="
ros2 launch demo_bringup namespaced.launch.py > /tmp/v_ns.log 2>&1 &
LP=$!
sleep 4
NODES="$(ros2 node list 2>/dev/null)"
echo "$NODES" | grep -q '/demo/talker'   && ok "节点在 /demo 命名空间下" || bad "节点命名空间不对"
echo "$NODES" | grep -q '/demo/listener' && ok "listener 也在 /demo 下"     || bad "listener 命名空间不对"
wait $LP

echo
if [ $FAIL -eq 0 ]; then echo "ALL CHECKS PASSED"; else echo "SOME CHECKS FAILED"; fi
exit $FAIL
