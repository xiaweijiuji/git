"""namespaced.launch.py —— 用 GroupAction + PushRosNamespace 给节点加命名空间。

作用：talker / listener 都被塞进 /demo 命名空间，话题随之变成 /demo/chatter，
      用 `ros2 node list` 能看到 /demo/talker、/demo/listener。
GroupAction 默认 scoped=True：命名空间只在组内生效，组外不受影响（这里顺便演示这一点）。
"""
import signal

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    GroupAction,
    LogInfo,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.events.matchers import matches_action
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    topic = LaunchConfiguration('topic')
    namespace = LaunchConfiguration('namespace')

    talker = Node(
        package='demo_nodes_cpp', executable='talker', name='talker',
        output='screen', remappings=[('chatter', topic)],
    )
    listener = Node(
        package='demo_nodes_cpp', executable='listener', name='listener',
        output='screen', remappings=[('chatter', topic)],
    )

    # 组内先推命名空间，再把两个节点放进去：两者共享 /<namespace>/chatter。
    demo_group = GroupAction(
        scoped=True,
        actions=[
            PushRosNamespace(namespace),
            talker,
            listener,
        ],
    )

    # 事件照旧生效：talker 退出后关掉 listener，然后整个 launch 收尾。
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

    return LaunchDescription([
        DeclareLaunchArgument('topic', default_value='chatter'),
        DeclareLaunchArgument('namespace', default_value='demo',
                              description='GroupAction 内两个节点共用的命名空间'),
        demo_group,
        on_talker_exit,
        on_listener_exit,
    ])
