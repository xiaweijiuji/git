"""basic.launch.py —— 最小可用 launch：同时启动 talker 与 listener。

演示三件事：
  1. DeclareLaunchArgument 声明可配置项（topic、talker 节点名）；
  2. Node action 里用 LaunchConfiguration 读取这些参数；
  3. 用 remappings 把节点内硬编码的话题名改为运行时指定的话题。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # LaunchConfiguration 只是一个"占位符"，真正的取值发生在 launch 执行期。
    topic = LaunchConfiguration('topic')
    talker_name = LaunchConfiguration('talker_name')

    return LaunchDescription([
        DeclareLaunchArgument(
            'topic', default_value='chatter',
            description='talker 发布 / listener 订阅的话题名'),
        DeclareLaunchArgument(
            'talker_name', default_value='talker',
            description='talker 节点的名字（影响 ros2 node list 里的显示）'),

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
    ])
