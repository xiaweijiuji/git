# ROS2 Humble Launch 事件联动（talker / listener / monitor）

## 验收速查：哪条要求看哪个文件

| 作业条目 | 点这个文件 |
| --- | --- |
| 三个包 colcon 通过无警告 | `src/` 全部 → 截图 `01_colcon_build.png` |
| 基础 1：basic.launch.py | `demo_bringup/launch/basic.launch.py` → 截图 `02` |
| 基础 2：chain.launch.py 事件链 | `demo_bringup/launch/chain.launch.py` → 截图 `03` |
| 进阶 3：TimerAction 延时 3 s | 在 `chain.launch.py` 里（`monitor_delay` 默认 `3.0`） |
| 进阶 4：GroupAction 命名空间 | `namespaced.launch.py` → 截图 `05` |
| 进阶 5：use_logger + IfCondition | `chain.launch.py` → 截图 `03` / `04` 对比 |
| 挑战 6：IncludeLaunchDescription | `stack.launch.py` → 截图 `06` |
| 挑战 7：launch vs lifecycle | `docs/lifecycle-vs-launch-events.md` |
| 验收 4：monitor 写文件 | `stack.launch.py` 跑完看 `monitor_log.txt`（截图 `06`）；chain 只看 monitor 启停日志 |

后面正文按功能顺序逐块讲代码，最后第 11 节是同一张对照表的明细版（多一列"证据"）。

## 简介

一个工作空间、三个功能包，用 Python launch 的**事件机制**把节点串成一条能自己跑完、自己退出的流水线：

```
talker 发满 10 条 -> 正常退出
        └─ OnProcessExit(talker)  -> LogInfo + 只给 listener 发 SIGINT
listener 退出
        └─ OnProcessExit(listener) -> 延时 3 s 启动 monitor
monitor 启动
        └─ OnProcessStart(monitor) -> 5 s 后给它发 SIGINT
monitor 打印 graceful 日志并退出
        └─ OnProcessExit(monitor)  -> EmitEvent(Shutdown()) 结束整个 launch
```

全程不需要按 Ctrl+C，`ros2 launch demo_bringup chain.launch.py` 会跑完并自行退出（本机实测 19 s，退出码 0）。

---

## 0. 环境与快速开始

- 系统：WSL2 / Ubuntu 22.04.5
- ROS2：Humble（`/opt/ros/humble`）
- 构建：`colcon`（ament_cmake）

```bash
cd ~/launch_task_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --allow-overriding demo_nodes_cpp
source install/setup.bash

ros2 launch demo_bringup basic.launch.py            # talker + listener
ros2 launch demo_bringup chain.launch.py            # 核心：事件链自动跑完
ros2 launch demo_bringup namespaced.launch.py       # GroupAction 命名空间
ros2 launch demo_bringup stack.launch.py            # 组合式 launch + monitor 落盘
```

### 目录结构

```
launch_task_ws/
├── src/
│   ├── demo_nodes_cpp/          ament_cmake (rclcpp) —— talker / listener
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   └── src/{talker.cpp, listener.cpp}
│   ├── demo_monitor/            ament_cmake (rclcpp) —— monitor
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   └── src/monitor.cpp
│   └── demo_bringup/            ament_cmake（纯 launch 包，无节点代码）
│       ├── CMakeLists.txt
│       ├── package.xml          exec_depend: demo_nodes_cpp / demo_monitor
│       └── launch/
│           ├── basic.launch.py
│           ├── chain.launch.py
│           ├── namespaced.launch.py
│           └── stack.launch.py
├── docs/
│   ├── screenshots/             实拍终端截图（01~06）
│   └── lifecycle-vs-launch-events.md   挑战任务 7 的调研结论
├── scripts/
│   ├── capture_terminal.sh      用 Xvfb+xterm+scrot 拍终端截图的可复现脚本
│   └── verify_all.sh            一键回归（18 项检查）
├── README.md                    本文：按功能顺序逐块讲代码
└── agent.md                     给后续 agent 看的项目说明
```

### 关于 `demo_nodes_cpp` 这个名字

任务书指定的包名 `demo_nodes_cpp` 与 ROS2 Humble 自带的示例包**重名**（`ros2 pkg list | grep demo_nodes_cpp` 本就有 `/opt/ros/humble` 里的那一份）。overlay 覆盖 underlay 是 ROS2 的正常机制，但 `colcon` 会提示"正在覆盖已构建的包"。

因为任务书明确要求这个包名，这里选择**显式覆盖**，把风险变成一行可解释的参数：

```bash
colcon build --symlink-install --allow-overriding demo_nodes_cpp
```

含义是：我确实要用工作空间里的同名包盖过 `/opt/ros/humble` 里的那个。覆盖不涉及头文件导出（本包不导出任何 header），所以不存在 include 顺序陷阱；运行时 source 过 `install/setup.bash` 后，`ros2 run demo_nodes_cpp talker` 解析到的是本工作空间的版本。加上这个参数后构建日志零警告（见截图 01）。

---

## 1. 功能一：talker —— 发满 10 条后自己退出

### 1.1 需求对应的三个决定

| 需求 | 实现手段 |
| --- | --- |
| 1 Hz 发布 `hello <计数>` | `create_wall_timer(1000ms)` + `std::to_string(count_)` |
| 发满 10 条**自己退出** | 计数到 10 时 `rclcpp::shutdown()`，`spin()` 返回后 `main` return 0 |
| 退出码必须是 0 | 走 `rclcpp::shutdown()` 而不是 `std::exit()` / `abort()` |

### 1.2 代码逐块解释

**块 1：把"需求"写成常量**

```cpp
namespace
{
constexpr int kTotalMessages = 10;                                // 发布满 10 条后退出
constexpr auto kPublishPeriod = std::chrono::milliseconds(1000);   // 1 Hz
constexpr const char * kTopic = "chatter";                         // 可被 launch remapping 覆盖
}  // namespace
```

- 放在匿名 `namespace` 里：内部链接，别的编译单元看不到，也不会和 `demo_monitor` 里的同名常量冲突。
- `kTotalMessages` / `kPublishPeriod` 是"实验参数"：改任务要求（比如发 20 条、2 Hz）只改这里，`publish_once()` 逻辑不用动。
- `kTopic` 是**源码里写死的话题名**。这一点很关键：`basic.launch.py` 和 `chain.launch.py` 都用 `remappings=[('chatter', topic)]` 把它改写成运行时话题。源码不处理参数，改名完全交给 launch —— 这正是任务要求"在 Node action 中用 remappings 重映射 topic"要观察的现象。

**块 2：构造函数——建 publisher 和 1 Hz 定时器**

```cpp
Talker()
: Node("talker"), count_(0)
{
  publisher_ = this->create_publisher<std_msgs::msg::String>(kTopic, 10);
  timer_ = this->create_wall_timer(kPublishPeriod, std::bind(&Talker::publish_once, this));
  RCLCPP_INFO(
    this->get_logger(), "talker up: will publish %d messages on '%s' at 1 Hz",
    kTotalMessages, kTopic);
}
```

- 节点名 `talker` 是默认名，launch 里若传 `talker_name:=my_talker` 会把它覆盖掉（`Node(name=...)` 优先于源码里的名字）。
- `create_publisher(..., 10)` 第二个参数是 QoS 的历史深度；`create_wall_timer(1s, cb)` 用 wall clock（不是仿真时间），所以不需要 `use_sim_time`，直接就是真实 1 Hz。
- `std::bind(&Talker::publish_once, this)` 把成员函数绑成 `void()` 回调；`create_wall_timer` 需要一个无参可调用对象。
- 启动时打印"我要发几条、发到哪个话题"，是为了让截图里能直接确认参数生效。

**块 3：`publish_once()`——发布、计数、到点收尾**

```cpp
void publish_once()
{
  std_msgs::msg::String message;
  message.data = "hello " + std::to_string(count_);
  RCLCPP_INFO(this->get_logger(), "publishing: '%s'", message.data.c_str());
  publisher_->publish(message);
  ++count_;

  if (count_ >= kTotalMessages) {
    timer_->cancel();
    RCLCPP_INFO(
      this->get_logger(), "published %d messages, shutting down with exit code 0", count_);
    rclcpp::shutdown();
  }
}
```

逐行逻辑：

1. 构造 `std_msgs::msg::String`，内容是 `hello 0` … `hello 9`。**计数从 0 开始**，所以 10 条消息是 `hello 0` 到 `hello 9`，和"第几条"一一对应，截图里好核对。
2. 先打日志再发布：日志时间戳和消息到达时间对得上，便于排查"到底发出去没有"。
3. `++count_` 放在发布之后，判断 `>= 10` 放在自增之后：第 10 条（`hello 9`）发布完成的那一刻就收尾，**不多发也不少发**。
4. `timer_->cancel()` 先停定时器，避免在 `shutdown()` 生效前的下一拍又进一次回调。
5. `rclcpp::shutdown()` 把 context 置为 invalid。正在 `rclcpp::spin()` 的 `main` 会因此返回 —— 这是"自己退出"的关键。**没有**用 `exit(0)`：那样会跳过 context 析构，DDS 端点来不及优雅下线，launch 侧有时会看到退出的时机错乱。
6. 打印 `shutting down with exit code 0` 是给人看的证词：后面 launch 打印 `process has finished cleanly` 正好与它对应。

**块 4：`main`——让"正常返回"落地**

```cpp
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Talker>();
  rclcpp::spin(node);   // 收到 shutdown 后返回
  rclcpp::shutdown();   // 幂等，保证 context 干净
  return 0;             // 退出码 0：launch 的 OnProcessExit 才能看到正常退出
}
```

- `spin(node)` 是阻塞的：只有 context 被 shutdown（自己调用 / 收到 SIGINT）才返回。
- 返回后再调一次 `rclcpp::shutdown()` 是幂等的，目的是覆盖"被 Ctrl+C 打断"的路径，保证任何情况下 context 都被清理。
- `return 0` 决定了 launch 里那句 `process has finished cleanly`。如果这里 `return 1`，`OnProcessExit` 仍然会触发，但日志会变成 `process has died [pid …, exit code 1]`，事件链的"正常收尾"语义就不对了。

---

## 2. 功能二：listener —— 只负责听，绝不主动退出

### 2.1 代码逐块解释

**块 1：订阅与回调**

```cpp
subscription_ = this->create_subscription<std_msgs::msg::String>(
  kTopic, kQueueDepth, std::bind(&Listener::on_message, this, std::placeholders::_1));
RCLCPP_INFO(
  this->get_logger(), "listener up: waiting on '%s' (never exits on its own)", kTopic);
```

- 话题同样是硬编码的 `chatter`，由 launch 的 remapping 改写 —— 与 talker 保持对称，保证"改一次参数，两个节点同时改"。
- `std::placeholders::_1`：订阅回调只有一个参数（消息），绑成 `void(const String::SharedPtr&)`。
- 启动日志里明写 `never exits on its own`，是为了让截图自带解释：这条链要断，只能靠外部事件。

**块 2：收到消息就打印**

```cpp
void on_message(const std_msgs::msg::String::SharedPtr msg)
{
  RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg->data.c_str());
}
```

- 用 `SharedPtr`（而不是 `const &`）是 rclcpp 订阅回调的惯用签名，避免生命周期歧义。
- 只打印、不计数、不退出 —— **listener 没有任何自终止条件**。这正是任务要求的"进程本身不会主动退出，需要靠 launch 事件被关闭"。

**块 3：被关闭时的证词**

```cpp
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Listener>();
  rclcpp::spin(node);        // 只有 context 被 shutdown（SIGINT / launch 事件）时才返回
  node->report_shutdown();
  rclcpp::shutdown();
  return 0;
}
```

```cpp
void report_shutdown() const
{
  RCLCPP_INFO(this->get_logger(), "listener received SIGINT from launch, exiting gracefully");
}
```

- `spin` 返回的唯一原因就是 context 被 shutdown；而 listener 自己从不调用它 → 只可能是外部 SIGINT 或 launch 关机。
- 返回后补一条 `listener received SIGINT from launch`：截图里这条日志紧跟在 `sending signal 'SIGINT' to process[listener-2]` 后面，等于用运行证据证明"是 launch 关的它，不是它自己退的"。
- `RCLCPP_INFO` 在 context 关闭后仍可安全调用（日志不依赖 context 是否 valid），所以放在 `rclcpp::shutdown()` 之前打印。

---

## 3. 功能三：monitor —— 醒目的启动日志 + 消息落盘 + 自己退出

### 3.1 需求点怎么落到代码上

| 需求 | 实现 |
| --- | --- |
| 启动时打印醒目日志（含 pid） | `RCLCPP_INFO(..., "[monitor] started, pid=%d, topic='%s', log='%s'", getpid(), ...)` |
| 收到的每条消息追加写入文本文件 | `std::ofstream` + `std::ios::app`，每条写完 `flush()` |
| **启动满 15 秒自动退出**（补充说明二选一，本项目选这条） | `steady_clock` 记下启动时刻，100 ms 定时器里比较是否到 15 s |
| 捕获 SIGINT 后打印关闭日志**并主动退出** | `std::signal(SIGINT, on_sigint)` 只置标志位；100 ms 定时器里做真正的收尾 |

### 3.2 代码逐块解释

**块 1：信号处理只做一件事**

```cpp
volatile std::sig_atomic_t g_shutdown_requested = 0;

void on_sigint(int /*signum*/)
{
  g_shutdown_requested = 1;
}
```

- 信号处理器运行在**中断上下文**里，能安全做的只有"写一个 `volatile sig_atomic_t`"。在里面调 `RCLCPP_INFO`、`std::ofstream::flush`、`malloc` 都可能死锁（它们是 async-signal-unsafe）。
- 所以处理器只翻标志位，真正的"打印日志 + 关文件 + shutdown"放到普通线程的定时器里去执行。这是本项目里最容易写错的一处。
- 定时器同时负责另一条退出路径："启动满 15 秒"（见块 5）。两条路谁先到谁生效，所以 monitor 既不会因为没人发消息而永久挂着，也不会因为没人来关它而退出不了。

**块 2：构造——参数、打开日志、订阅、轮询定时器**

```cpp
Monitor()
: Node("monitor"), received_(0), start_(std::chrono::steady_clock::now())
{
  log_path_ = this->declare_parameter<std::string>("log_path", "monitor_log.txt");
  open_log();

  subscription_ = this->create_subscription<std_msgs::msg::String>(
    kTopic, kQueueDepth, std::bind(&Monitor::on_message, this, std::placeholders::_1));

  // 100 ms 轮询：既看 SIGINT 标志位，也看"15 秒寿命"是否到点。
  ticker_ = this->create_wall_timer(
    std::chrono::milliseconds(100), std::bind(&Monitor::check_shutdown, this));

  RCLCPP_INFO(..., "[monitor] started, pid=%d, ...");
  RCLCPP_INFO(..., "[monitor] exit policy: %d s lifetime or SIGINT, whichever comes first", ...);
}
```

- `start_(std::chrono::steady_clock::now())` 记下启动时刻，用 `steady_clock` 而不是系统时间：它是单调时钟，用户改系统时间、NTP 校时都不会让 15 秒变长或变短。
- `declare_parameter<std::string>("log_path", "monitor_log.txt")` 让落盘路径可配（launch 里用 `parameters=[{'log_path': ...}]` 覆盖）。默认是**相对路径**，相对进程的工作目录；从 `~/launch_task_ws` 启动 launch，文件就落在 `~/launch_task_ws/monitor_log.txt`。
- 订阅放在定时器之前：保证第一拍轮询开始时订阅已建立，不会漏掉启动瞬间的消息。
- 100 ms 的 `ticker_` 是"信号→业务逻辑"的搬运工：轮询周期决定了收到 SIGINT 到真正退出之间最多 100 ms 的延迟，远小于 launch 默认 5 s 的 SIGTERM 升级超时，所以永远不会走到"被强杀"。
- 第二条 banner 把退出策略写进日志：验收时不用翻代码，看到 `exit policy: 15 s lifetime or SIGINT` 就知道这台机器上的 monitor 会怎么退。

**块 3：打开文件（append 模式 + 绝对路径回显）**

```cpp
void open_log()
{
  log_abs_path_ = std::filesystem::absolute(log_path_).string();
  log_.open(log_path_, std::ios::out | std::ios::app);
  if (!log_.is_open()) {
    throw std::runtime_error("cannot open monitor log file: " + log_abs_path_);
  }
  RCLCPP_INFO(this->get_logger(), "[monitor] appending to '%s'", log_abs_path_.c_str());
}
```

- `std::ios::app` 是"追加"语义，多次运行不会互相覆盖 —— 与本任务"把收到的每条消息**追加**写入"一致。
- `std::filesystem::absolute()` 把相对路径解析成绝对路径并回显：截图里能直接看到文件落在哪，避免"文件到底写哪去了"的经典困惑。
- 打不开就直接抛异常：宁可启动失败，也不要装作出了一切正常、结果一条都没写进去。

**块 4：每条消息一行，立刻 flush**

```cpp
void on_message(const std_msgs::msg::String::SharedPtr msg)
{
  log_ << "msg#" << received_ << ": '" << msg->data << "'\n";
  log_.flush();
  ++received_;
  RCLCPP_INFO(
    this->get_logger(), "[monitor] logged msg#%d '%s' to %s",
    received_ - 1, msg->data.c_str(), log_abs_path_.c_str());
}
```

- 行格式 `msg#0: 'hello 0'`：序号 + 原始内容，既能验证"收到了几条"，也能验证"内容对不对"。
- `flush()` 每条都刷：即使进程随后被 SIGKILL，已收到的消息也已经落盘，验收时 `cat monitor_log.txt` 一定有内容。
- 日志里打印 `log_abs_path_` 而不是 `log_path_`：给人看的是绝对路径，能直接复制去 `cat`。

**块 5：两条退出路径都收敛到 `shutdown_gracefully()`**

```cpp
void check_shutdown()
{
  if (g_shutdown_requested != 0) {
    shutdown_gracefully("SIGINT received");
    return;
  }
  // 补充说明：monitor 必须能自己退出。到点就走，不等消息、不等 launch 来关。
  if (std::chrono::steady_clock::now() - start_ >= kAutoExitAfter) {
    shutdown_gracefully("15 s lifetime reached");
  }
}

void shutdown_gracefully(const char * reason)
{
  if (shutting_down_) {
    return;   // 两条退出路径可能同时命中，只走一次
  }
  shutting_down_ = true;
  RCLCPP_INFO(
    this->get_logger(),
    "[monitor] shutting down gracefully (%s, %d messages logged)", reason, received_);
  if (log_.is_open()) {
    log_.flush();
    log_.close();
  }
  rclcpp::shutdown();   // 让 main 里的 spin() 返回，进程以 0 退出
}
```

- 两个触发器（SIGINT 标志位、15 秒到点）都收敛到同一个 `shutdown_gracefully()`：先打日志、再关文件、最后 `shutdown()`。顺序反过来就可能出现"日志打了、文件没关"或"文件关了、日志还想再写"。
- `shutting_down_` 是幂等开关：两条路径可能在同一拍命中（比如刚好 15 秒时收到 SIGINT），只执行一次，否则会打两行日志、甚至对着已关闭的文件再 flush。
- `reason` 进日志，是为了让截图自己会说话：`SIGINT received` 表示"被 launch 关掉的"，`15 s lifetime reached` 表示"自己到点退出的"。本项目两场运行各演示一条：chain 演示前者，stack 演示后者。
- `rclcpp::shutdown()` 让 `main` 的 `spin` 返回 → `main` return 0 → launch 看到 `process has finished cleanly`，`OnProcessExit` 才会触发。**只打日志不退出，`OnProcessExit` 永远不会来，这是这次补充说明特意点出的坑。**

**块 6：`main` 里"接管"SIGINT**

```cpp
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // 覆盖 rclcpp 默认的 SIGINT 处理器：由我们自己决定"优雅退出"的时机与日志。
  std::signal(SIGINT, on_sigint);
  auto node = std::make_shared<Monitor>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
```

- `rclcpp::init()` 会装一个默认的 SIGINT 处理器（直接 `shutdown`，不打日志）。这里在 init **之后**用 `std::signal` 覆盖它，把"退出时机"拿到自己手里 —— 这样才会先打 `[monitor] shutting down gracefully` 再退。
- 覆盖之后要自己负责调 `rclcpp::shutdown()`：这一步在 `check_shutdown()` 里做，`main` 里再调一次是幂等的兜底。
- 退出码同样是 0，所以 `OnProcessExit(monitor)` 收到的 returncode 也是 0。

---

## 4. 功能四：`basic.launch.py` —— 参数化 + remapping

### 4.1 需求映射

- 同时启动 talker 和 listener → 两个 `Node`
- `DeclareLaunchArgument` 提供 `topic`（默认 `chatter`）、`talker_name`（默认 `talker`）
- `Node` action 里用 `LaunchConfiguration` 读参数，用 `remappings` 重映射话题

### 4.2 代码逐块解释

**块 1：`LaunchConfiguration` 是"占位符"，不是值**

```python
topic = LaunchConfiguration('topic')
talker_name = LaunchConfiguration('talker_name')
```

- `generate_launch_description()` 在**解析期**只被执行一次，此时 `topic:=xxx` 还没确定；`LaunchConfiguration` 表示"执行这个 action 时再去上下文里取 `topic` 的值"。
- 所以这两个对象可以在多个 `Node` 里共用一个实例，彼此没有状态。

**块 2：声明参数**

```python
DeclareLaunchArgument(
    'topic', default_value='chatter',
    description='talker 发布 / listener 订阅的话题名'),
DeclareLaunchArgument(
    'talker_name', default_value='talker',
    description='talker 节点的名字（影响 ros2 node list 里的显示）'),
```

- `default_value` 必须写成**字符串**：所有 launch 参数在上下文里都是字符串，`--show-args` 显示的也是字符串形式。
- `description` 会出现在 `ros2 launch demo_bringup basic.launch.py --show-args` 里，是自文档。
- 不声明就传 `topic:=xxx` 会报错（unknown launch argument），所以"声明"是"可配置"的前置条件。

**块 3：用参数 + remapping 起节点**

```python
Node(
    package='demo_nodes_cpp',
    executable='talker',
    name=talker_name,          # 名字来自 launch 参数
    output='screen',           # 节点日志直接打到终端
    remappings=[('chatter', topic)],   # 源码里的 chatter -> 运行时话题
),
Node(
    package='demo_nodes_cpp',
    executable='listener',
    name='listener',
    output='screen',
    remappings=[('chatter', topic)],
),
```

- `package` + `executable` 决定跑哪个可执行文件（`install/demo_nodes_cpp/lib/demo_nodes_cpp/talker`）。
- `name=talker_name`：把源码里的 `Node("talker")` 改名；`ros2 node list` 里就会显示 `/my_talker`。
- `output='screen'`：不写的话节点 stdout 进日志文件，终端看不到 `publishing: 'hello 0'`，演示和截图都不成立。
- `remappings=[('chatter', topic)]`：把节点内名为 `chatter` 的 topic **重映射**到 `topic` 参数的值。注意 left 可以写相对名（`chatter`）也可以写全名（`/chatter`）；写相对名时按节点所在命名空间解析，这也是后面 `namespaced.launch.py` 里 remapping 依然生效的原因。
- 两个 Node 用**同一个** `topic` 占位符：一次 `topic:=demo_topic` 就让生产和消费同时改到 `/demo_topic`，不需要改任何 C++ 代码。

**一个容易困惑的细节**：传 `topic:=demo_topic` 后，talker 的启动 banner 里仍然打印 `on 'chatter'` —— 因为 `kTopic` 是**源码里**的名字，`remappings` 是在 rclcpp 建好 publisher 之后由中间件层改写的，节点代码看不到改写结果。所以"改名成功没有"不能看节点日志里的名字，要看 `ros2 topic list` 里有没有 `/demo_topic`（或者 listener 是否照样收到消息）。实测 `basic.launch.py topic:=demo_topic talker_name:=my_talker`：节点名变成 `my_talker`，两个节点在 `/demo_topic` 上照常收发。

---

## 5. 功能五（核心）：`chain.launch.py` —— 事件链

### 5.1 先看整体：谁在什么时候被启动

| 时刻 | 发生了什么 | 由谁触发 |
| --- | --- | --- |
| t=0 | talker、listener 启动 | `LaunchDescription` 列表里的两个 Node |
| t≈10s | talker 发完 10 条，`rclcpp::shutdown()`，退出码 0 | talker 自己 |
| t≈10s | 打日志 + 给 listener 发 SIGINT | `OnProcessExit(talker)` |
| t≈10s | listener 退出码 0 | 上面那条 SIGINT |
| t≈13s | monitor 启动 | `OnProcessExit(listener)` 里的 `TimerAction(3s)` |
| t≈18s | 给 monitor 发 SIGINT | `OnProcessStart(monitor)` 里的 `TimerAction(5s)` |
| t≈18s | monitor 打印 graceful 日志，退出码 0 | monitor 的 SIGINT 处理 |
| t≈18s | `EmitEvent(Shutdown())`，launch 整体收尾 | `OnProcessExit(monitor)` |

**monitor 不在启动列表里** —— 这是本任务最反直觉、也最该讲清的一点：它只作为"动作"出现在事件处理器的 `on_exit` 中，被事件链点名时才真正被 launch。

### 5.2 代码逐块解释

**块 1：导入与"只声明、不启动"的三个节点**

```python
import signal

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler, TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.events import Shutdown
from launch.events.matchers import matches_action
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
```

```python
talker = Node(package='demo_nodes_cpp', executable='talker', name='talker',
              output='screen', remappings=[('chatter', topic)])
listener = Node(package='demo_nodes_cpp', executable='listener', name='listener',
                output='screen', remappings=[('chatter', topic)])
monitor = Node(package='demo_monitor', executable='monitor', name='monitor',
               output='screen', remappings=[('chatter', topic)])
```

- `import signal` 是为了拿 `signal.SIGINT`（事件里要传 `signal_number`）。
- `SignalProcess` 来自 `launch.events.process`：它是"给**某一个**进程发信号"的事件，和"整个 launch 关机"的 `Shutdown` 是两回事。
- 三个 `Node` 只是**Python 对象**，构造它们不会启动进程。它们真正被执行（`execute()`）才有进程。所以 `monitor` 定义在这里、却不在 `LaunchDescription` 列表里，就实现了"定义好了但先不跑"。

**块 2：一个可复用的"只关一个进程"的小工具**

```python
def sigint_to(target):
    """构造"只给某一个进程发 SIGINT"的事件（shutdown 单个进程，而非整个 launch）。"""
    return EmitEvent(event=SignalProcess(
        signal_number=signal.SIGINT,
        process_matcher=matches_action(target),
    ))
```

- `SignalProcess` 需要知道"发给谁"，方式是 `process_matcher`——一个 `ExecuteProcess -> bool` 的判定函数。launch 会把事件分发给所有进程，matcher 返回 `True` 的那个才收信号。
- `matches_action(target)` 是 launch 官方提供的 matcher（`launch/events/matchers.py`），实现就是 `lambda action: action == target_action`。因为 `launch_ros.actions.Node` 继承自 `ExecuteProcess`，用 `Node` 对象去匹配进程是成立的 —— 这一点决定了"用 Node 对象做 target_action"能同时用于 `OnProcessExit` 和 `SignalProcess`。
- 用 `SIGINT` 而不是 `SIGKILL`：SIGINT 让节点走自己的"优雅退出"路径（listener 打 `exiting gracefully`、monitor 打 `shutting down gracefully`），也才有 `process has finished cleanly` 的 returncode 0。

**块 3：① talker 退出 → 打日志 + 关 listener**

```python
on_talker_exit = RegisterEventHandler(OnProcessExit(
    target_action=talker,
    on_exit=[
        LogInfo(msg='[chain] talker exited (10 messages sent) -> closing listener'),
        sigint_to(listener),
    ],
))
```

- `RegisterEventHandler` 把 handler 注册进 launch 的事件总线；`OnProcessExit(target_action=talker)` 表示"只关心 talker 的退出事件"（其他进程退出不触发）。
- `on_exit` 里的 action 会**按顺序**被执行：先 `LogInfo`，再 `EmitEvent(SignalProcess)`。
- `LogInfo` 是"断言式日志"：截图里看到它，就说明事件确实被处理了，而不是"碰巧一起退了"。
- 这里只关 listener、不关整个 launch —— 如果在这里直接 `Shutdown`，monitor 就永远没机会启动，链就断了。**"逐级关门"是本任务的核心手法**。

**块 4：② listener 退出 → 延时 3 s 启动 monitor（含 `use_logger:=false` 的兜底）**

```python
on_listener_exit = RegisterEventHandler(OnProcessExit(
    target_action=listener,
    on_exit=[
        LogInfo(msg='[chain] listener closed -> monitor will start after the delay'),
        TimerAction(
            period=monitor_delay,
            condition=IfCondition(use_logger),
            actions=[
                LogInfo(msg='[chain] starting monitor now'),
                monitor,
            ],
        ),
        LogInfo(
            msg='[chain] use_logger:=false -> skipping monitor, finishing launch',
            condition=UnlessCondition(use_logger),
        ),
        TimerAction(
            period=monitor_delay,
            condition=UnlessCondition(use_logger),
            actions=[EmitEvent(event=Shutdown(reason='use_logger:=false, chain finished'))],
        ),
    ],
))
```

- `TimerAction(period=monitor_delay, ...)`：`period` 接受替换（`SomeSubstitutionsType`），`monitor_delay` 默认 `'3.0'`，即"延时 3 秒"这条进阶要求。延时期间 launch 继续处理别的事件，不阻塞。
- `condition=IfCondition(use_logger)`：条件为假时，**整个 `TimerAction` 都不执行**，里面的 `monitor` 自然也不会启动。这就是"用 `IfCondition` 控制事件链中是否启动 monitor"。
- 为什么还要一条 `UnlessCondition` 分支？因为整条链的收尾依赖"monitor 退出"这个事件。`use_logger:=false` 时 monitor 不存在，就永远不会有人触发 `Shutdown`，launch 会**挂在那里不结束**。所以给 false 分支单独安排一次 `Shutdown`：没有 logger，就在同样延时后直接收尾。`LogInfo` 也带 `UnlessCondition`，避免 true 分支时打出误导性的日志。
- 两个 `TimerAction` 的 `period` 都是 `monitor_delay`，所以两种配置下"listener 退出 → launch 结束"的时间点一致，对比起来只差"有没有 monitor"这一个变量。

**块 5：③ monitor 启动 → 给它一个"寿命"**

```python
on_monitor_start = RegisterEventHandler(OnProcessStart(
    target_action=monitor,
    on_start=[
        LogInfo(msg='[chain] monitor is up -> it will be stopped after its lifetime'),
        TimerAction(
            period=monitor_lifetime,
            actions=[
                LogInfo(msg='[chain] monitor lifetime elapsed -> sending SIGINT'),
                sigint_to(monitor),
            ],
        ),
    ],
))
```

- `OnProcessStart` 在 monitor **已启动**（拿到 pid）时触发，比 `OnProcessExit` 更适合"启动后延时"这种需求：定时器的起点是"真正跑起来了"，不是"声明了这个 action"。
- 为什么要主动关 monitor？任务书原文给了两条路："监听 monitor 退出事件，或在其启动后延时关闭它"。monitor 现在自带 15 秒自退兜底，但**事件链仍然会在 5 秒时提前关它**：一是把"事件关闭单个进程"这条路径演示出来（退出日志里是 `SIGINT received`，不是 `15 s lifetime reached`），二是不用为了看它退而把整场演示拖到 15 秒以后。
- `period=monitor_lifetime` 默认 `'5.0'`。这一步之后，monitor 收到 SIGINT → 打 graceful 日志 → 退出码 0。

**块 6：④ monitor 退出 → 整体 Shutdown**

```python
on_monitor_exit = RegisterEventHandler(OnProcessExit(
    target_action=monitor,
    on_exit=[
        LogInfo(msg='[chain] monitor exited gracefully -> shutting down the whole launch'),
        EmitEvent(event=Shutdown(reason='event chain completed')),
    ],
))
```

- `EmitEvent(event=Shutdown(...))` 是 launch 的"全局关机"事件：所有还在跑的进程收到 SIGINT，launch 自己退出。
- 到这一步三个节点都已结束、日志都打完了，所以 `Shutdown` 是**收尾**而不是**打断**。这就是"不需要手动 Ctrl+C"的落点。
- `reason` 会出现在 launch 的关机日志里，便于排查"这场 launch 是被谁叫停的"。

**块 7：`LaunchDescription` —— 只把该启动的放进去**

```python
return LaunchDescription([
    DeclareLaunchArgument('topic', default_value='chatter', ...),
    DeclareLaunchArgument('use_logger', default_value='true', ...),
    DeclareLaunchArgument('monitor_delay', default_value='3.0', ...),
    DeclareLaunchArgument('monitor_lifetime', default_value='5.0', ...),

    talker,
    listener,
    on_talker_exit,
    on_listener_exit,
    on_monitor_start,
    on_monitor_exit,
])
```

- 列表里是 `talker`、`listener` 和**四个 handler**，没有 `monitor` —— monitor 只作为事件处理器的动作出现。
- 顺序有意义：`talker`、`listener` 先入列，保证它们在事件到达前就已启动；handler 注册在它们之后也无妨，因为 launch 的事件是异步派发的，事件到达时 handler 必然已注册。
- 四个 `DeclareLaunchArgument` 让整条链的时间参数可调（例如 `monitor_delay:=0.5` 缩短演示时间），`--show-args` 可以列出全部。

### 5.3 "关闭单个 listener"用的是哪个方案

补充说明里说"launch 没有直接关闭单个 Node action 的 API"，这半句是对的：没有 `Shutdown(node)` 这种写法，`Shutdown` 事件只作用于**整个 launch**。但 launch 另有一个原生事件 `launch.events.process.SignalProcess`，专门"给某一个进程发一个信号"，launch 自己在 Ctrl+C 收尾时用的就是它（`launch/actions/execute_local.py` 里为 `SignalProcess` 注册了处理器，收到后对匹配的进程 `send_signal`）。

所以本项目的做法属于补充说明里**方案 C 的思路**——`OnProcessExit(talker)` 触发一个事件、由 listener 侧响应退出；只是那个"自定义事件"换成了 launch 内置的 `SignalProcess`，listener 侧用 rclcpp 的 SIGINT 处理来响应：

```python
EmitEvent(event=SignalProcess(
    signal_number=signal.SIGINT,
    process_matcher=matches_action(listener),   # 按对象身份只匹配 listener
))
```

为什么不用另外两个方案：

- **方案 A**（listener 自己计数到 10 后退出）：要改节点语义，而任务书明确要求 listener"本身不会主动退出"——A 会把这条演示点抹掉，也就没法证明"是 launch 关的它"。
- **方案 B**（`pkill -INT listener`）：靠进程名匹配，和 launch 的进程管理脱节，进程名重名就会误杀，属于 workaround。
- **方案 C**（本项目）：事件由 launch 发、信号发给确切的进程对象（`matches_action` 比较的是同一个 `ExecuteProcess` 实例），listener 保持"不会自己退"的语义，退出码仍是 0，日志里还会留下 `sending signal 'SIGINT' to process[listener-2]` 作为证据。

---

## 6. 功能六：`namespaced.launch.py` —— GroupAction + 命名空间

### 6.1 代码逐块解释

**块 1：把两个节点塞进同一个 `GroupAction`**

```python
demo_group = GroupAction(
    scoped=True,
    actions=[
        PushRosNamespace(namespace),
        talker,
        listener,
    ],
)
```

- `GroupAction` 是"容器 action"：它不启动任何东西，只是把一组 action 打包，并按顺序让它们执行。这里用它把 `PushRosNamespace` 和两个 `Node` 绑成一组，**作用域内共享命名空间**。
- `PushRosNamespace(namespace)` 来自 `launch_ros.actions`：它把当前 launch context 的 ROS 命名空间压栈为 `/demo`。之后的 `Node` 在构造进程时会读取这个 context 值，于是节点名变成 `/demo/talker`、`/demo/listener`，话题变成 `/demo/chatter`。
- `scoped=True`（默认值）：命名空间/配置只在组内生效，组外自动回滚。所以这个文件不会污染同一 launch 里的其他 action —— 顺便演示了 `GroupAction` 的"作用域"语义。
- 注意 `remappings=[('chatter', topic)]` 仍然有效：命名空间只影响**相对名**的解析，`chatter` 先被重映射成 `topic`（也是相对名），再被解析成 `/demo/chatter`。

**块 2：组内节点的事件依然可用**

```python
on_talker_exit = RegisterEventHandler(OnProcessExit(
    target_action=talker,
    on_exit=[
        LogInfo(msg='[ns] talker exited -> closing listener'),
        EmitEvent(event=SignalProcess(
            signal_number=signal.SIGINT,
            process_matcher=matches_action(listener),
        )),
    ],
))
on_listener_exit = RegisterEventHandler(OnProcessExit(
    target_action=listener,
    on_exit=[
        LogInfo(msg='[ns] listener closed -> shutdown'),
        EmitEvent(event=Shutdown(reason='namespaced demo finished')),
    ],
))
```

- 事件匹配用的是**对象身份**，与命名空间无关：节点在 `/demo` 下叫 `/demo/talker`，但 `target_action=talker` 仍然精确命中。
- 这里把 `SignalProcess` 直接内联进 `on_exit`，不经过 `sigint_to()` 包装：只有一个调用点，不必抽象。
- 收尾比 chain 简单：talker 退出 → 关 listener → listener 退出 → `Shutdown`。没有 monitor，因为这一节要演示的是命名空间，不是事件链。

**块 3：`ros2 node list` 的验证方式**

```bash
ros2 launch demo_bringup namespaced.launch.py &
sleep 4
ros2 node list          # /demo/listener  /demo/talker
ros2 topic list | grep chatter   # /demo/chatter
```

- 必须在 launch **还在跑**的时候查：`talker` 10 s 后自己退出，`listener` 也随之被关，晚了就什么都看不到。截图 05 就是在第 4 秒查的。

---

## 7. 功能七：`stack.launch.py` —— 组合式设计（IncludeLaunchDescription）

### 7.1 为什么需要这个文件

`chain.launch.py` 里 monitor 是在 talker **退出之后**才启动的，那时 10 条消息早已发完 —— 所以 chain 那场运行里 `monitor_log.txt` 必然是空的（截图 03 里 `0 messages logged` 就是这个原因，这是**符合设计**的，不是 bug）。补充说明也确认了这一点：验收第 4 条改为"在 basic 或单独 launch 中验证写文件，chain 只验证 monitor 的启动/关闭日志"。

所以落盘能力放在这里验证，而要验证它就需要一个 monitor 与 talker **同时在线**的场景 —— 顺便正好用来做挑战任务 6：把 `basic.launch.py` 作为子 launch 复用。

### 7.2 代码逐块解释

**块 1：把 `basic.launch.py` 当子 launch 引入**

```python
basic = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([
        PathJoinSubstitution([FindPackageShare('demo_bringup'), 'launch', 'basic.launch.py']),
    ]),
    launch_arguments={'topic': topic}.items(),
)
```

- `FindPackageShare('demo_bringup')` 在**运行期**解析到 `install/demo_bringup/share/demo_bringup`，所以不用写死绝对路径，工作空间搬到哪都能跑。
- `PathJoinSubstitution([...])` 拼出 `<share>/launch/basic.launch.py`，同样是运行期求值。
- `PythonLaunchDescriptionSource` 说明这是 Python 写的 launch 文件（对应的是 `XMLLaunchDescriptionSource` / `YAMLLaunchDescriptionSource`）。
- `launch_arguments={'topic': topic}.items()`：把本文件的 `topic` 透传给子 launch。子 launch 里同名参数会被覆盖，这就是"参数向上暴露"的写法。`basic.launch.py` 本身不需要知道有人在 include 它。

**块 2：在子 launch 旁边挂一个 monitor**

```python
monitor = Node(
    package='demo_monitor', executable='monitor', name='monitor',
    output='screen', remappings=[('chatter', topic)],
)
```

- 组合式设计的要点：**子 launch 管一组，父 launch 管编排**。`basic` 负责 talker+listener，父文件只补一个 monitor，两者用同一个 `topic` 对齐。
- monitor 的 `log_path` 用默认值 `monitor_log.txt`，所以文件落在 launch 的工作目录（`~/launch_task_ws`）。

**块 3：定时收尾**

```python
TimerAction(
    period=shutdown_after,
    actions=[
        LogInfo(msg='[stack] demo window elapsed -> graceful shutdown'),
        EmitEvent(event=Shutdown(reason='stack demo finished')),
    ],
),
```

- `shutdown_after` 默认 `'20.0'`，刻意排在 monitor 的 15 秒寿命之后：talker 10 s 发完 10 条、monitor 记满 10 行，15 s 时 monitor **自己**退出，20 s 才统一 `Shutdown`。
- 于是 monitor 的退出日志是 `shutting down gracefully (15 s lifetime reached, 10 messages logged)` —— 一条日志同时证明两件事：它确实收到了 10 条消息，而且它是**自己到点退的**，不是被 launch 掐掉的。
- 20 s 的 `Shutdown` 只负责收剩下的 listener，日志里会出现 `listener received SIGINT from launch`。
- 之后 `main` 里的 `cat monitor_log.txt` 展示落盘内容，10 行 `msg#0..9` 与 10 条消息一一对应。

---

## 8. 进阶任务对比：`use_logger:=true` vs `false`

| 运行 | 现象 | 退出方式 |
| --- | --- | --- |
| `chain.launch.py`（默认 true） | listener 关后 3 s 出现 `[chain] starting monitor now`，monitor 打启动 banner，5 s 后打 graceful 日志 | `OnProcessExit(monitor)` → `Shutdown`，约 19 s 自行结束 |
| `chain.launch.py use_logger:=false` | 打 `[chain] use_logger:=false -> skipping monitor, finishing launch`，**没有** monitor 的启动 banner 与 graceful 日志 | 3 s 后由 `UnlessCondition` 分支的 `Shutdown` 收尾，约 14 s 自行结束 |

两次运行都"不需要 Ctrl+C"，但 false 分支少了一个节点、少了两行日志 —— 说明 `IfCondition` 控制的是**事件链的分支**，而不是"节点启动后再判断"。

---

## 9. 挑战任务 7：launch 事件机制 vs ROS2 lifecycle

launch 的事件机制只看得到进程——节点起来、退出、退出码，所以它负责按顺序起停和收尾，却管不到节点内部，也没法让节点停在"配好了但还没激活"的状态。lifecycle 是节点自带的状态机（`unconfigured → inactive → active → finalized`），切换由节点自己执行、外部只能请求，因此能安全地"加载但不激活"。一句话：launch 管进程何时出现与消失，lifecycle 管节点以什么状态活着。

（同一段话也单独放在 `docs/lifecycle-vs-launch-events.md`，交作业时可以直接贴。）

---

## 10. 运行结果（实拍终端截图）

截图由 `scripts/capture_terminal.sh` 生成：Xvfb 起虚拟屏幕 → xterm 里跑真实命令 → `scrot` 截屏，不是后期渲染的文字图。

**01 编译通过（零警告）**

![colcon build](docs/screenshots/01_colcon_build.png)

**02 `basic.launch.py`：两个节点同时在线，talker 发完 10 条自行退出**

![basic](docs/screenshots/02_basic.png)

**03 `chain.launch.py`：整条事件链跑完并自行退出（monitor 由事件链关闭，exit code 0）**

![chain](docs/screenshots/03_chain.png)

**04 `chain.launch.py use_logger:=false`：没有 monitor，launch 仍然自行结束**

![chain no logger](docs/screenshots/04_chain_no_logger.png)

**05 `namespaced.launch.py`：`/demo/talker`、`/demo/listener`、`/demo/chatter`**

![namespace](docs/screenshots/05_namespace.png)

**06 `stack.launch.py`：组合式 launch，monitor 记满 10 条后 15 s 自己退出，`monitor_log.txt` 十行落盘**

![stack](docs/screenshots/06_stack_and_log.png)

---

## 11. 验收清单对照（明细，含证据）

| 任务书要求 | 落点 | 证据 |
| --- | --- | --- |
| 三个包 colcon 编译通过、无警告 | `src/*` | 截图 01 |
| `basic.launch.py` 同时起 talker+listener | `demo_bringup/launch/basic.launch.py` | 截图 02 |
| `DeclareLaunchArgument` 提供 topic / talker_name | 同上 | `--show-args`、`topic:=…` 实跑 |
| `Node` 里用 `LaunchConfiguration` + `remappings` | 同上 | 截图 02、README §4 |
| `chain.launch.py` 事件链、自动退出 | `demo_bringup/launch/chain.launch.py` | 截图 03（19 s，exit 0） |
| talker 退出 → LogInfo + 关 listener | `OnProcessExit(talker)` | 截图 03 三行连续日志 |
| listener 退出 → 启动 monitor | `OnProcessExit(listener)` + `TimerAction` | 截图 03 `starting monitor now` |
| monitor 退出 → `EmitEvent(Shutdown())` | `OnProcessExit(monitor)` | 截图 03 末行 `exit code: 0` |
| 进阶：延时 3 s 启动 | `monitor_delay` 默认 `3.0` | 截图 03 时间戳差 3 s |
| 进阶：GroupAction 命名空间 `demo` | `namespaced.launch.py` | 截图 05 |
| 进阶：`use_logger` + `IfCondition` 对比 | `chain.launch.py` | 截图 03 / 04 |
| 挑战：`IncludeLaunchDescription` 复用 | `stack.launch.py` | 截图 06 |
| 挑战：launch 事件 vs lifecycle | `docs/lifecycle-vs-launch-events.md` | README §9 |
| **补充说明**：monitor 启动满 15 s 自行退出 | `demo_monitor/src/monitor.cpp` | 截图 06：`15 s lifetime reached` + `process has finished cleanly` |
| **补充说明**：SIGINT 后打印并退出 | 同上 | 截图 03：`SIGINT received` + `process has finished cleanly` |
| **补充说明**：写文件改在 basic/单独 launch 验证 | `stack.launch.py` 的 `monitor_log.txt` | 截图 06 底部 10 行；chain 不承担 |

---

## 12. 踩过的坑 / 注意点

1. **`demo_nodes_cpp` 与 ROS2 自带包重名**：构建要加 `--allow-overriding demo_nodes_cpp`，理由见 §0。
2. **信号处理器里不能打日志**：`RCLCPP_INFO` 在信号上下文里可能死锁；本项目的 handler 只写 `volatile sig_atomic_t`，真正的收尾放在 100 ms 定时器里。
3. **`std::signal` 必须在 `rclcpp::init` 之后调用**：否则会被 rclcpp 自己的 SIGINT 处理器覆盖掉，`[monitor] shutting down gracefully` 就不会出现。
4. **`monitor_log.txt` 是相对路径**，相对进程工作目录。换目录启动 launch，文件就落在别处；启动日志里打印的绝对路径可以用来确认。
5. **chain 里 monitor 收不到消息是设计使然**：它在 talker 退出之后才启动。补充说明也把验收 4 改成"在 basic 或单独 launch 里验证写文件"，落盘能力看 `stack.launch.py`。
6. **`use_logger:=false` 必须有独立的 `Shutdown` 分支**：否则没有任何事件会结束 launch，会一直挂着。
7. **`signal.SIGKILL` 不可用于"优雅关闭"**：杀进程不留 returncode 0，`process has finished cleanly` 不会出现，事件链语义就变了。
8. **monitor 有两条退出路径**：SIGINT（被 launch 关）和 15 秒到点（自己退）。日志里的 `reason` 能区分：chain 打 `SIGINT received`，stack 打 `15 s lifetime reached`。如果只看到这行日志、却看不到紧随其后的 `process has finished cleanly`，说明 `rclcpp::shutdown()` 没被真正调用 —— 补充说明点名的就是这个坑。
9. **只"打印"不退出，`OnProcessExit` 永远不来**：monitor 的关闭日志必须和 `rclcpp::shutdown()` 成对出现，否则整条事件链停在原地等一个永远不会发生的事件。

---

## 13. 按《补充说明》的修订记录

补充说明发了四条，逐条对照本项目改了什么、证据在哪：

| 补充说明要求 | 处理 | 证据 |
| --- | --- | --- |
| monitor 必须能自行退出（15 s 或 5 条消息，二选一，README 说明） | **选"启动满 15 秒"**：`kAutoExitAfter = 15s`，100 ms 定时器用 `steady_clock` 判断到点，到点打卡关文件后 `rclcpp::shutdown()` | 截图 06：`[monitor] exit policy: 15 s lifetime or SIGINT` 与 `shutting down gracefully (15 s lifetime reached, 10 messages logged)` |
| 关闭 listener 需说明用哪个方案 | 采用**方案 C 的思路**：`OnProcessExit(talker)` 触发 launch 内置的 `SignalProcess`，按对象身份只给 listener 发 SIGINT（详见 §5.3） | 截图 03：`sending signal 'SIGINT' to process[listener-2]` → `listener received SIGINT from launch` → `process has finished cleanly` |
| monitor 收不到消息的时序问题：验收 4 改为在 basic/单独 launch 验证写文件，chain 只验证启停日志 | 落盘改由 `stack.launch.py` 验证（10 行）；`chain.launch.py` 只演示启动/关闭日志 | 截图 06 底部 10 行；截图 03 无落盘要求 |
| SIGINT 捕获后要打印**并退出**，不能只打印 | `shutdown_gracefully()` 统一做"打日志 → 关文件 → `rclcpp::shutdown()`"，两条退出路径都走它，`shutting_down_` 保证只执行一次 | 截图 03 / 06 都出现 `process has finished cleanly`（returncode 0） |
