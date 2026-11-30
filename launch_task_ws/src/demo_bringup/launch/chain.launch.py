"""chain.launch.py —— 事件链：让一次 launch 自己跑完、自己优雅退出。

事件链（全程无需 Ctrl+C）：

    talker 发满 10 条 -> 正常退出(0)
        └─ OnProcessExit(talker)  -> LogInfo + 给 listener 发 SIGINT（只关它一个）
    listener 退出
        └─ OnProcessExit(listener) -> 延时 3 s 启动 monitor（use_logger:=true 时）
    monitor 启动
        └─ OnProcessStart(monitor) -> 5 s 后给 monitor 发 SIGINT（它自身另有 15 s 自退兜底）
    monitor 收到 SIGINT -> 打印 graceful 日志 -> 退出(0)
        └─ OnProcessExit(monitor)  -> LogInfo + EmitEvent(Shutdown())
    整个 launch 自动结束
"""
import signal

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    LogInfo,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.events import Shutdown
from launch.events.matchers import matches_action
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    topic = LaunchConfiguration('topic')
    use_logger = LaunchConfiguration('use_logger')
    monitor_delay = LaunchConfiguration('monitor_delay')
    monitor_lifetime = LaunchConfiguration('monitor_lifetime')

    # ---- 三个节点：先都声明出来，但 monitor 不放进启动列表 ----
    # 只有被事件链"点名"启动时，monitor 才会真正跑起来，这正是本任务的看点。
    talker = Node(
        package='demo_nodes_cpp', executable='talker', name='talker',
        output='screen', remappings=[('chatter', topic)],
    )
    listener = Node(
        package='demo_nodes_cpp', executable='listener', name='listener',
        output='screen', remappings=[('chatter', topic)],
    )
    monitor = Node(
        package='demo_monitor', executable='monitor', name='monitor',
        output='screen', remappings=[('chatter', topic)],
    )

    # 收尾三步：日志 -> 打信号 -> 退出，复用同一个 matcher，语义一眼可读。
    def sigint_to(target):
        """构造"只给某一个进程发 SIGINT"的事件（shutdown 单个进程，而非整个 launch）。"""
        return EmitEvent(event=SignalProcess(
            signal_number=signal.SIGINT,
            process_matcher=matches_action(target),
        ))

    # ---- ① talker 退出：打日志 + 关掉 listener ----
    on_talker_exit = RegisterEventHandler(OnProcessExit(
        target_action=talker,
        on_exit=[
            LogInfo(msg='[chain] talker exited (10 messages sent) -> closing listener'),
            sigint_to(listener),
        ],
    ))

    # ---- ② listener 退出：延时 3 s 启动 monitor（use_logger 为真时）----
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
            # use_logger:=false 时没有 monitor，也就没有"等 monitor 退出"的机会，
            # 所以这条支路自己安排一次 Shutdown，保证 launch 仍然自动结束。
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

    # ---- ③ monitor 启动：给它一个"寿命"，到点发 SIGINT 让它优雅退出 ----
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

    # ---- ④ monitor 退出：整条链走完，请求 launch 整体 Shutdown ----
    on_monitor_exit = RegisterEventHandler(OnProcessExit(
        target_action=monitor,
        on_exit=[
            LogInfo(msg='[chain] monitor exited gracefully -> shutting down the whole launch'),
            EmitEvent(event=Shutdown(reason='event chain completed')),
        ],
    ))

    return LaunchDescription([
        DeclareLaunchArgument('topic', default_value='chatter',
                              description='所有节点共用的话题名'),
        DeclareLaunchArgument('use_logger', default_value='true',
                              description='true 时事件链会启动 monitor，false 时跳过'),
        DeclareLaunchArgument('monitor_delay', default_value='3.0',
                              description='listener 退出后等几秒再启动 monitor'),
        DeclareLaunchArgument('monitor_lifetime', default_value='5.0',
                              description='monitor 启动后存活多少秒被事件链关闭。'
                                          'monitor 自身还有 15 s 自退兜底；这里刻意提前关它，'
                                          '用来演示"事件关闭单个进程"这条路径'),

        talker,
        listener,
        on_talker_exit,
        on_listener_exit,
        on_monitor_start,
        on_monitor_exit,
    ])
