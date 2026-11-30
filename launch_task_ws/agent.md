# agent.md —— 给 agent 的项目说明

一个 ROS2 Humble 工作空间，用 **launch 事件链**把 `talker → listener → monitor` 串成"自己跑完、自己退出"的流水线。目标读者是下一个要改这个仓库的 agent。

深层的逐块代码讲解在 `README.md`；这里只写**动手前必须知道的**：契约、命令、陷阱。

---

## 1. 这是什么，东西在哪

```
src/demo_nodes_cpp/   talker（1 Hz 发 10 条后自退）+ listener（永不自退）
src/demo_monitor/     monitor（启动 banner / 消息落盘 / 15 s 自退或 SIGINT 退出）
src/demo_bringup/     纯 launch 包：basic / chain / namespaced / stack 四个 launch
docs/screenshots/     验收截图（实拍，Xvfb+xterm+scrot）
scripts/              重新生成截图的脚本
```

- 全部 C++ 节点都用 `ament_cmake` + `rclcpp`；launch 全是 Python launch。
- 节点内话题名硬编码为 `chatter`，改名**只走 launch remapping**。看到 `remappings=[('chatter', topic)]` 是刻意的，别把话题名改成参数。

## 2. 不可破坏的契约

改动前先读这张表，任何一条被破坏都算回归：

| 契约 | 表现 | 破坏后的症状 |
| --- | --- | --- |
| talker 发满 10 条后退出码 **0** | `process has finished cleanly` | 用 `exit()`/返回非 0 → 事件链语义错、日志变 `process has died` |
| listener **没有**自终止条件 | 只能被 SIGINT 关闭 | 加超时/计数退出 → `chain` 的"逐级关门"演示失效 |
| monitor 必须能**自己退出**（补充说明的硬要求） | 15 s 到点 或 SIGINT，退出码 0 | 删掉 15 s 兜底 → 没有发布者时 monitor 永久挂着 |
| monitor 的 SIGINT 处理只在定时器里做收尾 | handler 只写 `volatile sig_atomic_t` | 在 handler 里 `RCLCPP_INFO`/`flush` → 可能死锁 |
| `std::signal(SIGINT, …)` 在 `rclcpp::init` **之后** | graceful 日志能打印 | 放前面会被 rclcpp 覆盖，日志消失 |
| `chain.launch.py` 全程无需 Ctrl+C | 约 19 s 自行 exit 0 | 任何 handler 漏掉 → launch 挂住 |
| `use_logger:=false` 也有收尾路径 | 约 14 s 自行 exit 0 | 只删 monitor 的分支 → 永远不结束 |
| chain 里 monitor 收到 **0** 条消息 | `0 messages logged` | 这不是 bug，见下 |

**关于 `0 messages logged`**：`chain.launch.py` 的 monitor 在 talker 退出后 3 s 才启动，消息早已发完 —— 这是设计。要证明落盘能力用 `stack.launch.py`（monitor 与 talker 同时在线，应看到 `10 messages logged` + `monitor_log.txt` 十行）。**不要**为了"让 chain 也有消息"去改时序。老师后来发的《补充说明》也是这个口径（验收 4 改为在 basic/单独 launch 里验写文件），四条要求逐条对照见 README §13。

## 3. 构建与运行

```bash
cd ~/launch_task_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --allow-overriding demo_nodes_cpp
source install/setup.bash
```

- `--allow-overriding demo_nodes_cpp` 是**必需**的：任务书指定的包名与 `/opt/ros/humble` 里的示例包重名。去掉它会多一条 override 警告（构建仍能过，但验收要求"无警告"）。
- 四个场景：

```bash
ros2 launch demo_bringup basic.launch.py                       # 双节点，约 10 s 后 talker 退出，listener 常驻
ros2 launch demo_bringup chain.launch.py                       # 事件链，约 19 s 自行结束
ros2 launch demo_bringup chain.launch.py use_logger:=false      # 无 monitor，约 14 s 自行结束
ros2 launch demo_bringup stack.launch.py                       # 组合 launch，约 22 s 结束，写 monitor_log.txt；monitor 在 15 s 自退
ros2 launch demo_bringup namespaced.launch.py                  # 与 basic 类似，但节点在 /demo 下
```

`monitor_log.txt` 落在**启动 launch 时的当前目录**（相对路径），所以先 `cd ~/launch_task_ws`。

## 4. 验证清单（改完必跑）

按顺序做完，全部命中才算没坏：

1. 构建：`Summary: 3 packages finished`，无 `warning:`。
2. `chain.launch.py`：日志依次包含 `talker exited` → `listener received SIGINT` → `starting monitor now` → `monitor is up` → `monitor lifetime elapsed` → `monitor] shutting down gracefully` → `monitor exited gracefully` → `shutting down the whole launch`，最后退出码 0，**没有**人按过 Ctrl+C。
3. `use_logger:=false`：出现 `skipping monitor`，**没有** monitor 的 `started, pid=`，退出码 0。
4. `stack.launch.py`：日志出现 `15 s lifetime reached`（monitor 自己退），之后 `cat monitor_log.txt` 恰好 10 行 `msg#0..9`。
5. `namespaced.launch.py` 运行中 `ros2 node list` 给出 `/demo/talker`、`/demo/listener`。

一条命令跑完 1~4：`bash scripts/verify_all.sh`（会打印每场的退出码）。

## 5. 改动的落点

- **加一个节点**：新建 `src/<pkg>/`（CMakeLists + package.xml + `src/*.cpp`），在 `demo_bringup/package.xml` 加 `exec_depend`，再在对应 launch 里加 `Node`。
- **加一步事件**：`RegisterEventHandler(OnProcessExit(target_action=X, on_exit=[...]))`；只想关某一个进程用 `EmitEvent(SignalProcess(signal_number=signal.SIGINT, process_matcher=matches_action(X)))`，**不要**用全局 `Shutdown` 代替（会掐断后面的链）。
- **调时序**：改 launch 参数 `monitor_delay` / `monitor_lifetime` / `shutdown_after`，不要改代码里的常量。
- **命名空间/参数透传**：仿 `namespaced.launch.py`（`GroupAction` + `PushRosNamespace`）和 `stack.launch.py`（`IncludeLaunchDescription` + `launch_arguments`）。

## 6. 局部陷阱

- `launch_ros.actions.Node` 是 `ExecuteProcess` 的子类，所以 `target_action=<Node>` 与 `matches_action(<Node>)` 都能匹配到进程；换成别的 action 类型就不成立。
- **launch 没有"关闭单个 Node"的 API**：`Shutdown` 只作用于整个 launch，关单个进程要用 `EmitEvent(SignalProcess(...))`（本项目做法）或 `ShutdownProcess`，别去找 `Shutdown(node=...)`。
- monitor 的两条退出路径（SIGINT、15 s 到点）都走 `shutdown_gracefully()`，且必须真的调 `rclcpp::shutdown()`；只打日志不退，`OnProcessExit` 永远不会触发。
- `TimerAction` 里的 action 只在**条件成立时**才执行；把 `monitor` 放进 `IfCondition(False)` 的 `TimerAction` 里，它就真的不会启动。
- `GroupAction` 默认 `scoped=True`：命名空间/配置在组结束时会回滚，组外 action 不受影响。
- 抓截图用 `scripts/capture_terminal.sh`（Xvfb + xterm + scrot，会裁掉黑边）。它包含 `colcon build` 的完整重建，跑之前确认没有其他构建在占用工作空间。
