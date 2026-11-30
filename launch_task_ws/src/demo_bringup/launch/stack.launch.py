"""stack.launch.py —— 组合式 launch：把 basic.launch.py 当作子 launch 复用。

这是挑战任务 6 的答案：总 launch 只负责"组装"，子 launch 负责"一组节点"。

  IncludeLaunchDescription(basic.launch.py)   -> talker + listener
  + monitor                                   -> 边跑边把消息写进 monitor_log.txt
  + 20 s 后 EmitEvent(Shutdown())             -> 让整场运行自动结束

时间是这样安排的：talker 10 s 发完 10 条 -> monitor 收满 10 条 -> monitor 在启动满 15 s 时
**自己**退出（补充说明要求的"monitor 必须能自行退出"）-> 20 s 时 launch 统一 Shutdown。
所以 monitor 的退出日志是 `15 s lifetime reached` 而不是 SIGINT，正好把"自退"和"被关"区分开。

之所以单独有这一个文件：chain.launch.py 里 monitor 是在 talker 退出之后才启动的，
那时已经没有消息可收；要证明 monitor 的落盘能力，需要一场 monitor 与 talker 同时在线的运行。
"""
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    TimerAction,
)
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    topic = LaunchConfiguration('topic')
    shutdown_after = LaunchConfiguration('shutdown_after')

    # 子 launch：只传 topic，其余参数沿用 basic.launch.py 自己的默认值。
    basic = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('demo_bringup'), 'launch', 'basic.launch.py']),
        ]),
        launch_arguments={'topic': topic}.items(),
    )

    monitor = Node(
        package='demo_monitor', executable='monitor', name='monitor',
        output='screen', remappings=[('chatter', topic)],
    )

    return LaunchDescription([
        DeclareLaunchArgument('topic', default_value='chatter'),
        DeclareLaunchArgument('shutdown_after', default_value='20.0',
                              description='整场运行多少秒后自动 Shutdown（要晚于 monitor 的 15 s 自退）'),

        basic,
        monitor,
        LogInfo(msg='[stack] basic.launch.py included + monitor attached'),
        TimerAction(
            period=shutdown_after,
            actions=[
                LogInfo(msg='[stack] demo window elapsed -> graceful shutdown'),
                EmitEvent(event=Shutdown(reason='stack demo finished')),
            ],
        ),
    ])
