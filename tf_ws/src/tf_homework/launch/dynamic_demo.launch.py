import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """题目 2：启动 turtlesim + 动态广播节点 + RViz（Fixed Frame = world）。

    键盘遥控需要真正的终端，launch 里不好带，所以单独开一个终端运行：
        ros2 run turtlesim turtle_teleop_key
    """
    share = get_package_share_directory('tf_homework')
    rviz_config = os.path.join(share, 'rviz', 'dynamic_demo.rviz')

    return LaunchDescription([
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            name='turtlesim',
            output='screen',
        ),
        Node(
            package='tf_homework',
            executable='dynamic_tf_broadcaster',
            name='dynamic_tf_broadcaster',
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
