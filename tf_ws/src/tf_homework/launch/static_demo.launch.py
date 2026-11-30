import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """题目 1：启动静态广播节点 + RViz（Fixed Frame 已设为 base_link）。"""
    share = get_package_share_directory('tf_homework')
    rviz_config = os.path.join(share, 'rviz', 'static_demo.rviz')

    return LaunchDescription([
        Node(
            package='tf_homework',
            executable='static_tf_broadcaster',
            name='static_tf_broadcaster',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
