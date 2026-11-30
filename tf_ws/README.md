# TF 树作业（tf_ws）

ROS 2 Humble。三问的实现都在 `src/tf_homework`，
逐块代码讲解、RViz 期望效果、常见坑都在包内的 README 里：
[`src/tf_homework/README.md`](src/tf_homework/README.md)。

## 编译

```bash
cd tf_ws
colcon build --packages-select tf_homework
source install/setup.bash
```

## 运行

| 内容 | 命令 |
|---|---|
| 题目 1 静态广播 + RViz | `ros2 launch tf_homework static_demo.launch.py` |
| 题目 2 动态广播 + RViz | `ros2 launch tf_homework dynamic_demo.launch.py` |
| 题目 3 监听器 | `ros2 run tf_homework tf_listener` |
| 一键自检（跑完自动清理） | `bash src/tf_homework/tools/verify.sh` |

不想用键盘遥控乌龟时，可以用脚本驱动：
`python3 src/tf_homework/scripts/drive_turtle.py`。

## 效果

- 录屏：`src/tf_homework/docs/rviz效果演示.mp4`（1920×1080，37 秒）
- 截图：`src/tf_homework/docs/static_rviz.png`、`src/tf_homework/docs/dynamic_rviz.png`
