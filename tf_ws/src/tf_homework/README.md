# TF 树作业：静态广播 / 动态广播 / 监听器

一个 ROS 2（Humble）包 `tf_homework`，把作业里的三问都实现了一遍：

| 题目 | 建出来的那条边 | 谁发布 | 话题 | 频率 |
|---|---|---|---|---|
| 1 静态 | `base_link` → `laser` | `static_tf_broadcaster` | `/tf_static` | 只发一次（闩锁） |
| 2 动态 | `world` → `turtle1` | `dynamic_tf_broadcaster` | `/tf` | 跟着 `/turtle1/pose`，约 62 Hz |
| 3 监听 | 查询 `base_link` → `laser` | `tf_listener` | — | 每 1 s 打印一次 |

最终 TF 树（两条边、三个坐标系）：

```
world ──(动态, 每帧更新)──> turtle1

base_link ──(静态, 只发一次)──> laser
```

配套的 RViz 效果录屏：[`docs/rviz效果演示.mp4`](docs/rviz效果演示.mp4)（1920×1080，37 秒，含静态段和动态段）。

---

## 1. 环境与编译

环境：**WSL 2 + Ubuntu 22.04 + ROS 2 Humble**（rviz2 11.2.x）。WSLg 已可直接弹图形窗口，不需要额外装 XServer。

本包依赖的包（Humble 里都在 `ros-humble-desktop` 内）：

```bash
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-turtlesim \
  ros-humble-tf2-tools
```

编译并加载工作空间：

```bash
# 源码放在 <工作空间>/src/tf_homework
cd ~/tf_ws
colcon build --packages-select tf_homework
source install/setup.bash
```

> 之后每个新终端都要先 `source /opt/ros/humble/setup.bash` 和 `source ~/tf_ws/install/setup.bash`。

### 1.1 一键自检（可选）

编译完成后，这条命令会把三道题的验收结果一次打印出来（自动起停节点，跑完自动清理）：

```bash
bash ~/tf_ws/src/tf_homework/tools/verify.sh
```

### 1.2 目录结构

```
tf_homework/
├── package.xml
├── CMakeLists.txt
├── include/tf_homework/             # 类声明（.hpp）
│   ├── static_tf_broadcaster.hpp    # 题目 1
│   ├── dynamic_tf_broadcaster.hpp   # 题目 2
│   └── tf_listener.hpp              # 题目 3
├── src/                             # 实现（.cpp）
│   ├── static_tf_broadcaster.cpp    # 题目 1
│   ├── dynamic_tf_broadcaster.cpp   # 题目 2
│   └── tf_listener.cpp              # 题目 3
├── launch/
│   ├── static_demo.launch.py        # 静态广播 + RViz（一屏看完）
│   └── dynamic_demo.launch.py       # turtlesim + 动态广播 + RViz
├── rviz/
│   ├── static_demo.rviz             # Fixed Frame = base_link
│   └── dynamic_demo.rviz            # Fixed Frame = world（俯视）
├── scripts/
│   └── drive_turtle.py              # 可选：不用键盘也能让乌龟跑起来
├── tools/
│   └── verify.sh                    # 一键自检
└── docs/                            # 截图 + 效果录屏
```

每个题目都是「`include/*.hpp` 放类声明 + `src/*.cpp` 放实现」的两文件结构。

---

## 2. 题目 1：静态广播 `base_link` → `laser`

### 2.1 怎么跑

```bash
# 一键：广播节点 + RViz（推荐，RViz 的 Fixed Frame 已经配好）
ros2 launch tf_homework static_demo.launch.py

# 或者纯命令行
ros2 run tf_homework static_tf_broadcaster
```

### 2.2 代码按顺序拆开讲

代码按 ROS 2 惯例拆成「声明」和「实现」两个文件：

| 文件 | 放什么 |
|---|---|
| `include/tf_homework/static_tf_broadcaster.hpp` | 类声明：继承谁、有哪些成员函数和成员变量 |
| `src/static_tf_broadcaster.cpp` | 构造函数、成员函数的实现，以及 `main()` |

**第 1 块 —— 头文件：守护宏 + 依赖**

```cpp
#ifndef TF_HOMEWORK__STATIC_TF_BROADCASTER_HPP_
#define TF_HOMEWORK__STATIC_TF_BROADCASTER_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
```

`#ifndef` / `#define` 是头文件守护宏，防止同一个头文件被重复展开（ROS 2 代码风格统一这么写，不写 `#pragma once`）。

| 头文件 | 作用 |
|---|---|
| `rclcpp/rclcpp.hpp` | ROS 2 的 C++ 客户端库：节点、日志、spin |
| `tf2_ros/static_transform_broadcaster.h` | 静态广播器本体 |
| `<memory>` | `std::shared_ptr` |

要发出去的消息类型 `TransformStamped`（`geometry_msgs/msg/transform_stamped.hpp`）和四元数（`tf2/LinearMath/Quaternion.h`）只在实现里用，
所以这两个 include 放在 `.cpp`，头文件里不出现 —— 实现改动不会牵动所有包含这个头文件的地方。

> 注意别和 `tf2_ros/transform_broadcaster.h`（动态的）搞混，两个类完全不同。

**第 2 块 —— 节点类与构造函数**

声明（`static_tf_broadcaster.hpp`）：

```cpp
class StaticTfBroadcaster : public rclcpp::Node
{
public:
  StaticTfBroadcaster();

private:
  void publish_static_transform();

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
};
```

实现（`static_tf_broadcaster.cpp`，成员函数用「类名::函数名」的形式定义）：

```cpp
StaticTfBroadcaster::StaticTfBroadcaster()
: Node("static_tf_broadcaster")
{
  tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
  publish_static_transform();
}
```

- `Node("static_tf_broadcaster")`：节点名，`ros2 node list` 里看到的就是它。
- `std::make_shared<...StaticTransformBroadcaster>(this)`：把 `this` 传进去，广播器就挂在这个节点上，跟着节点一起被管理（节点析构时它自动清理）。
- 构造函数里直接调用发布函数：**静态变换只发一次就够了**。

**第 3 块 —— 填「父子坐标系」和时间戳**

```cpp
geometry_msgs::msg::TransformStamped t;
t.header.stamp    = this->get_clock()->now();
t.header.frame_id = "base_link";   // 父坐标系（参考系）
t.child_frame_id  = "laser";       // 子坐标系（被描述的那个）
```

这一条边读作「**laser 在 base_link 坐标系下的位姿**」。
`header.frame_id` 是父，`child_frame_id` 是子 —— 写反了树就长反了。

**第 4 块 —— 平移：前 0.35 m、高 0.18 m**

```cpp
t.transform.translation.x = 0.35;
t.transform.translation.y = 0.00;
t.transform.translation.z = 0.18;
```

单位是米。`x` 向前、`y` 向左、`z` 向上（右手系）。

**第 5 块 —— 旋转：10° 必须换成弧度 0.1745**

```cpp
tf2::Quaternion q;
q.setRPY(0.0, 0.1745, 0.0);        // RPY = 横滚 roll / 俯仰 pitch / 偏航 yaw
t.transform.rotation.x = q.x();
t.transform.rotation.y = q.y();
t.transform.rotation.z = q.z();
t.transform.rotation.w = q.w();
```

- **tf 里角度一律用弧度**，`10° = 10 × π/180 = 0.1745 rad`，写成 `10` 会得到完全错误的结果。
- 「向下倾斜 10°」在 RPY 里就是绕 **y 轴**转 10°，所以第二个参数才是 0.1745。
- tf 内部用四元数存储，所以填表时要拆成 `x y z w` 四个分量。

**第 6 块 —— 发出去并打印**

```cpp
tf_broadcaster_->sendTransform(t);

RCLCPP_INFO(this->get_logger(), "静态变换已发布：%s -> %s",
  t.header.frame_id.c_str(), t.child_frame_id.c_str());
```

**第 7 块 —— main：必须 spin**

```cpp
rclcpp::init(argc, argv);
auto node = std::make_shared<StaticTfBroadcaster>();
rclcpp::spin(node);
rclcpp::shutdown();
```

`/tf_static` 用的是 **transient_local（闩锁）QoS**：消息只发一次，但会把最后一条留着，
**后启动的 rviz2 / tf2_echo 也能收到**。前提是发布者进程还活着 —— 所以必须 `spin`，
不能发完就 `return 0`，否则晚一步启动的程序就什么都收不到。

### 2.3 验证（这是本机实测输出）

```bash
ros2 run tf2_ros tf2_echo base_link laser
```

```
At time 0.0
- Translation: [0.350, 0.000, 0.180]
- Rotation: in Quaternion (xyzw) [0.000, 0.087, 0.000, 0.996]
- Rotation: in RPY (radian) [0.000, 0.174, 0.000]
- Rotation: in RPY (degree) [0.000, 9.998, 0.000]
- Matrix:
  0.985  0.000  0.174  0.350
  0.000  1.000  0.000  0.000
 -0.174  0.000  0.985  0.180
  0.000  0.000  0.000  1.000
```

和作业要求完全对上：translation `0.35 0.00 0.18`，rotation 约 `0.00 0.09 0.00 1.00`。

如果反过来查 `ros2 run tf2_ros tf2_echo laser base_link`，会得到：

```
- Translation: [-0.313, 0.000, -0.238]
- Rotation: in RPY (degree) [0.000, -9.998, 0.000]
```

**不是**简单的 `-0.35 / -0.18`。因为反过来是「逆变换」：
先反向旋转 −10°，再把平移取反投到这个旋转后的坐标系里，所以数值会变。
记住：**tf2_echo 的第一个参数是 target（站在谁的视角看），第二个是 source（看谁）**。

静态树也能一口气看全：

```bash
ros2 run tf2_tools view_frames          # 生成 frames.gv / frames.pdf
```

本机结果：

```
laser:
  parent: 'base_link'
  broadcaster: 'default_authority'
  rate: 10000.000          # 静态边，不按频率刷新
```

### 2.4 RViz 里应该看到什么

![静态广播在 RViz 里的样子](docs/static_rviz.png)

启动 `ros2 launch tf_homework static_demo.launch.py` 后：

1. 左侧 **Displays** 里 `Global Options → Fixed Frame` 是 **`base_link`**，`Global Status` 是绿色的 **Ok**。
2. 3D 视图中原地有一组坐标轴，标着 **`base_link`**（红=x、绿=y、蓝=z）。
3. 从它往斜上方偏右一点，有第二组坐标轴，标着 **`laser`**：
   - 位置在 base_link 的**前方 0.35 m、上方 0.18 m**；
   - 蓝色的 z 轴**往前倒**，和竖直方向差 10°（这就是那个俯仰角）。
4. 右侧 `tf2_echo` 窗口持续刷出 `Translation: [0.350, 0.000, 0.180]`，
   下面 `tf_listener` 窗口每秒打印一行同样的数值 —— 静态边不随时间变化。
5. 图上没有 `world`、`map` 之类的根节点：这棵树就两个坐标系。

> 如果 3D 视图里什么都看不见：检查 Fixed Frame 是否写错（比如写成了 `map`），
> 或者广播节点是否已经退出（静态节点一退出，后启动的 RViz 就收不到）。

---

## 3. 题目 2：动态广播 `world` → `turtle1`

### 3.1 怎么跑

```bash
# 一键：turtlesim + 动态广播 + RViz
ros2 launch tf_homework dynamic_demo.launch.py

# 另外开一个终端跑键盘遥控（launch 里不好带键盘输入，所以单独开）
ros2 run turtlesim turtle_teleop_key
```

不想手动按键、想复现录屏里的运动，可以改用脚本驱动：

```bash
python3 scripts/drive_turtle.py
```

### 3.2 代码按顺序拆开讲

| 文件 | 放什么 |
|---|---|
| `include/tf_homework/dynamic_tf_broadcaster.hpp` | 类声明 |
| `src/dynamic_tf_broadcaster.cpp` | 构造函数、位姿回调、`main()` |

**第 1 块 —— 头文件：守护宏 + 依赖**

```cpp
#ifndef TF_HOMEWORK__DYNAMIC_TF_BROADCASTER_HPP_
#define TF_HOMEWORK__DYNAMIC_TF_BROADCASTER_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"   // 注意：没有 Static
#include "turtlesim/msg/pose.hpp"
```

`turtlesim/msg/pose.hpp` 就是作业附里说的 `#include <turtlesim/msg/pose.hpp>`。
它必须留在头文件里，因为成员变量 `rclcpp::Subscription<turtlesim::msg::Pose>` 的类型依赖它；
而 `geometry_msgs/msg/transform_stamped.hpp`、`tf2/LinearMath/Quaternion.h`、`<functional>` 只在实现里用，放在 `.cpp`。

**第 2 块 —— 构造函数：广播器 + 订阅**

声明（`dynamic_tf_broadcaster.hpp`）：

```cpp
class DynamicTfBroadcaster : public rclcpp::Node
{
public:
  DynamicTfBroadcaster();

private:
  void on_pose(const turtlesim::msg::Pose::SharedPtr msg);

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
  long count_ = 0;
};
```

实现（`dynamic_tf_broadcaster.cpp`）：

```cpp
DynamicTfBroadcaster::DynamicTfBroadcaster()
: Node("dynamic_tf_broadcaster")
{
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
    "/turtle1/pose", 10,
    std::bind(&DynamicTfBroadcaster::on_pose, this, std::placeholders::_1));
}
```

- `TransformBroadcaster`（无 Static）发到普通话题 **`/tf`**，每帧都是新数据，不闩锁。
- `create_subscription<消息类型>(话题名, 队列长度, 回调)`：
  - `10` 是队列深度，位姿频率高，给小一点没关系；
  - `std::bind(&类::函数, this, _1)` 把成员函数变成回调，`_1` 就是那条消息。
- 回调签名必须是 `void on_pose(const turtlesim::msg::Pose::SharedPtr msg)`。

**第 3 块 —— 回调里把 Pose 翻译成 TransformStamped**

```cpp
void DynamicTfBroadcaster::on_pose(const turtlesim::msg::Pose::SharedPtr msg)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp    = this->get_clock()->now();   // Pose 没有 header，只能取当前时间
  t.header.frame_id = "world";                    // 父
  t.child_frame_id  = "turtle1";                  // 子
```

`turtlesim::msg::Pose` 只有 `x y theta linear_velocity angular_velocity`，**没有 header**，
所以时间戳只能自己取当前时刻。这也是「动态广播」和「静态广播」在写法上的关键差别之一。

**第 4 块 —— 平移就是乌龟坐标**

```cpp
  t.transform.translation.x = msg->x;
  t.transform.translation.y = msg->y;
  t.transform.translation.z = 0.0;     // 二维世界，永远贴地
```

**第 5 块 —— 旋转：只有 yaw，且直接就是 theta**

```cpp
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, msg->theta);      // 二维平面，只绕 z 轴转
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  t.transform.rotation.w = q.w();
```

`theta` 本身就是弧度（0 = 朝 +x，逆时针为正），**不需要再换算角度**。

**第 6 块 —— 发送 + 节流打印**

```cpp
  tf_broadcaster_->sendTransform(t);

  ++count_;
  if (count_ == 1 || count_ % 100 == 0) {   // 约 62 Hz，不能每条都打印
    RCLCPP_INFO(this->get_logger(),
      "world -> turtle1 : x=%.2f y=%.2f theta=%.2f rad （第 %ld 帧）",
      msg->x, msg->y, msg->theta, count_);
  }
}
```

**第 7 块 —— main**

```cpp
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DynamicTfBroadcaster>();
  rclcpp::spin(node);                    // 一直转，等着收消息
  rclcpp::shutdown();
  return 0;
}
```

和题目 1 的 `main` 一个写法：先把节点 `new` 出来存进 `node`，再交给 `spin`，
这样 `node` 的生命周期一目了然，而不是把 `std::make_shared` 藏在 `spin()` 的参数里。

### 3.3 验证（本机实测输出）

```bash
ros2 run tf2_ros tf2_echo world turtle1
```

让乌龟动起来以后，输出是持续变化的：

```
At time 1796040632.943916230
- Translation: [6.120, 7.900, 0.000]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.970, 0.244]
- Rotation: in RPY (radian) [0.000, -0.000, 2.650]
- Rotation: in RPY (degree) [0.000, -0.000, 151.811]
```

节点自身日志（节流后）：

```
[INFO] [dynamic_tf_broadcaster]: world -> turtle1 : x=5.54 y=5.54 theta=0.00 rad （第 1 帧）
[INFO] [dynamic_tf_broadcaster]: world -> turtle1 : x=6.12 y=7.90 theta=2.65 rad （第 600 帧）
```

要点：**translation 跟着乌龟位置变、rotation（yaw）跟着朝向变**，这两个都随消息刷新。

### 3.4 RViz 里应该看到什么

![动态广播在 RViz 里的样子](docs/dynamic_rviz.png)

启动 `ros2 launch tf_homework dynamic_demo.launch.py` 后：

1. `Global Options → Fixed Frame` 是 **`world`**，`Global Status` 绿色 Ok。
2. 视图是**俯视**（我把相机 Yaw 转了 −90°，让 +x 朝右、+y 朝上，和 turtlesim 窗口方向一致），
   底下一张 12×12 m 的网格。
3. 网格中央附近有一组坐标轴，标着 **`turtle1`**：红=x（乌龟朝前方向）、绿=y、蓝=z（朝上）。
4. 用 `turtle_teleop_key` 方向键操纵乌龟时：
   - **红轴方向跟着转**（yaw 跟着 `theta` 变）；
   - **整个坐标系在世界里平移**（x/y 跟着位置变）；
   - 右上角 TurtleSim 窗口里乌龟怎么走，RViz 里的坐标系就怎么动，两者一一对应。
5. 右下角 `tf2_echo` 窗口里的 `Translation` / `RPY (degree)` 也在同步跳变。

> 关键理解：Fixed Frame 固定成 `world`，所以「动的是 turtle1 这个子坐标系」；
> 如果反过来把 Fixed Frame 设成 `turtle1`，动的就变成世界了（相机跟着乌龟跑）。

---

## 4. 题目 3：监听器（每秒打印一次）

### 4.1 先分清 source 和 target（这是本题的考点）

C++ 里的调用是：

```cpp
tf_buffer_->lookupTransform(target_frame, source_frame, time);
```

含义：**把 `source` 坐标系里的数据换算到 `target` 坐标系下**，
返回的变换 = **source 在 target 中的位姿**（记作 `T_target←source`）。

本题要打印「`base_link` 到 `laser` 的平移和旋转」，也就是「激光雷达装在哪」，
所以：

| 角色 | 取值 | 为什么 |
|---|---|---|
| **target**（目标系 / 参照系） | `base_link` | 站在车体中心看 |
| **source**（源坐标系 / 被定位的） | `laser` | 要描述它在哪里 |

于是 `lookupTransform("base_link", "laser", ...)` 得到 `(0.35, 0, 0.18)`。
反之 `lookupTransform("laser", "base_link", ...)` 得到的是逆变换。

`tf2_echo` 的参数顺序和它一致：**第一个是 target，第二个是 source**，
所以 `tf2_echo base_link laser` 才打印出正的 0.35/0.18。

### 4.2 代码按顺序拆开讲

| 文件 | 放什么 |
|---|---|
| `include/tf_homework/tf_listener.hpp` | 类声明 |
| `src/tf_listener.cpp` | 构造函数、查询回调、`main()` |

**第 1 块 —— 头文件：守护宏 + 依赖**

```cpp
#ifndef TF_HOMEWORK__TF_LISTENER_HPP_
#define TF_HOMEWORK__TF_LISTENER_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
```

缓冲区（`tf2_ros::Buffer`）和监听器（`tf2_ros::TransformListener`）是成员变量，所以这两个头文件必须在 `.hpp` 里；
查询时才用到的 `tf2/LinearMath/Matrix3x3.h`（四元数转 RPY）、`tf2/time.h`（`TimePointZero`）、`<chrono>`（`1s`）放在 `.cpp`。

**第 2 块 —— 构造函数：Buffer + Listener + 定时器**

声明（`tf_listener.hpp`）：

```cpp
class TfListener : public rclcpp::Node
{
public:
  TfListener();

private:
  void on_timer();

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};
```

实现（`tf_listener.cpp`）：

```cpp
TfListener::TfListener()
: Node("tf_listener")
{
  tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  timer_ = this->create_wall_timer(1s, std::bind(&TfListener::on_timer, this));
}
```

三者分工：

| 对象 | 作用 |
|---|---|
| `tf2_ros::Buffer` | 存最近一段时间收到的所有变换，查询就是查它 |
| `tf2_ros::TransformListener` | 订阅 `/tf` 和 `/tf_static`，把消息灌进 Buffer（它自己不打印任何东西） |
| `create_wall_timer(1s, ...)` | 每 1 秒触发一次查询，满足「每秒打印一次」 |

**第 3 块 —— 查询**

```cpp
void TfListener::on_timer()
{
  geometry_msgs::msg::TransformStamped t;
  try {
    t = tf_buffer_->lookupTransform("base_link", "laser", tf2::TimePointZero);
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(this->get_logger(), "查询失败：%s", ex.what());
    return;
  }
```

- `tf2::TimePointZero` = 「取当前能拿到的最新值」。静态变换是时间无关的，动态变换则等价于「取最新帧」。
  比手写 `now()` 更稳，不会因为时间戳刚好对不上而抛 Extrapolation 错误。
- 查询**必须 try/catch**：广播节点没起来时 `lookupTransform` 会直接抛异常，不接就会崩。

**第 4 块 —— 打印平移、四元数，顺便转成角度**

```cpp
  const auto & tr = t.transform.translation;
  const auto & ro = t.transform.rotation;

  tf2::Quaternion q(ro.x, ro.y, ro.z, ro.w);
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

  RCLCPP_INFO(this->get_logger(),
    "base_link -> laser | translation: (%.3f, %.3f, %.3f) m | "
    "rotation: (%.5f, %.5f, %.5f, %.5f) | rpy(deg): (%.2f, %.2f, %.2f)",
    tr.x, tr.y, tr.z, ro.x, ro.y, ro.z, ro.w,
    roll * 180.0 / M_PI, pitch * 180.0 / M_PI, yaw * 180.0 / M_PI);
```

`getRPY()` 出来的是弧度，乘 `180/π` 变成度，方便和作业里的「10°」对照。

### 4.3 运行与实测输出

```bash
# 终端 1：先启动题目 1 的节点（顺序不能反，否则查询会失败）
ros2 run tf_homework static_tf_broadcaster

# 终端 2：监听器
ros2 run tf_homework tf_listener
```

```
[INFO] [tf_listener]: 监听器已启动，每秒查询一次 base_link -> laser
[INFO] [tf_listener]: base_link -> laser | translation: (0.350, 0.000, 0.180) m | rotation: (0.00000, 0.08714, 0.00000, 0.99620) | rpy(deg): (0.00, 10.00, 0.00)
[INFO] [tf_listener]: base_link -> laser | translation: (0.350, 0.000, 0.180) m | rotation: (0.00000, 0.08714, 0.00000, 0.99620) | rpy(deg): (0.00, 10.00, 0.00)
...
```

- 每 1 s 一行，数值恒定（静态边）。
- `rpy(deg): (0.00, 10.00, 0.00)` —— **pitch = 10°**，正是那个俯仰角。
- 如果先启动监听器再启动广播节点，前 1~2 秒会打印 `查询失败` + `请先启动题目 1 的 static_tf_broadcaster`，
  等广播节点起来后自动恢复正常（这段容错是故意留的，也顺便验证了异常处理）。

---

## 5. 一次性看整棵 TF 树

```bash
ros2 run tf2_tools view_frames        # 监听 5 秒，生成 frames_<时间戳>.gv / .pdf
```

两题同时跑时 `cat frames_*.gv` 的真实内容：

```
digraph G {
"world" -> "turtle1"[label=" Broadcaster: default_authority\nAverage rate: 30.811\nBuffer length: 5.615\n..."];
"base_link" -> "laser"[label=" Broadcaster: default_authority\nAverage rate: 10000.0\nBuffer length: 0.0\n..."];
}
```

- `/tf` 上的边有真实刷新率（`turtle1` 约 30.8 Hz，取决于本机负载）；
- `/tf_static` 上的边恒为 `10000`，表示「无限、只发一次」；
- 同名的 `.pdf` 是 dot 画好的树状图，直接打开就能看结构。

---

## 6. 录屏说明

文件：`docs/rviz效果演示.mp4`（1920×1080，15 fps，37 秒，直接从第一段开始，无片头）

| 时间 | 内容 |
|---|---|
| 0–18 s | **题目 1 静态广播**：RViz（Fixed Frame = base_link）里 base_link 与 laser 两组坐标轴；右侧 `tf2_echo base_link laser` 与 `tf_listener` 的真实输出 |
| 18–37 s | **题目 2 动态广播**：左 RViz（Fixed Frame = world）里 turtle1 坐标轴随乌龟运动；右上 TurtleSim 窗口；右下 `tf2_echo world turtle1` 数值跳变 |

录屏是用「逐窗口抓帧再合成」的方式在后台完成的，没有接管桌面。

---

## 7. 常见坑

| 现象 | 原因 / 解法 |
|---|---|
| `tf2_echo` 说 `frame does not exist` | 广播节点没启动，或已经退出（静态节点尤其容易发完就退） |
| 打印出来角度是 570° 这种怪值 | 把角度当弧度用了，`10°` 要写 `0.1745` |
| RViz 里 `Global Status` 报 `No tf data` | Fixed Frame 写错（比如写成 `map`），或节点没起 |
| RViz 里坐标系不动 | Fixed Frame 设成了子坐标系（如 `turtle1`），换个参照系看；或订阅话题名不对 |
| 编译报找不到 `turtlesim` | `package.xml` 加 `<depend>turtlesim</depend>`，`CMakeLists.txt` 的 `ament_target_dependencies` 里也要加 |
| 监听器一启动就崩 | `lookupTransform` 没包 try/catch，异常直接抛到 main |
| 静态边偶尔「消失」 | 静态广播节点被 Ctrl+C 了，`transient_local` 的历史没人维护了 |

---

## 8. 一句话总结

- **静态**：`StaticTransformBroadcaster` + `/tf_static` + 只发一次 + 节点必须常驻。
- **动态**：`TransformBroadcaster` + `/tf` + 订阅位姿后每帧重发 + 时间戳取 `now()`。
- **监听**：`Buffer` 存、`TransformListener` 收、`lookupTransform(target, source)` 查，别忘了 try/catch。
