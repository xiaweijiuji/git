#!/usr/bin/env python3
"""可选：不用键盘也能让乌龟跑一段有代表性的轨迹，用来复现录屏里的运动。

用法：
    ros2 run turtlesim turtlesim_node          # 终端 1
    ros2 run tf_homework dynamic_tf_broadcaster # 终端 2
    python3 scripts/drive_turtle.py             # 终端 3

运动幅度限制在出生点 1.2 m 以内，保证 RViz 俯视图里 turtle1 的坐标轴始终可见。
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class Drive(Node):
    def __init__(self):
        super().__init__('turtle_drive')
        self.pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.t0 = self.get_clock().now()
        self.create_timer(0.05, self.tick)

    def tick(self):
        t = (self.get_clock().now() - self.t0).nanoseconds / 1e9
        m = Twist()
        if t < 3.0:              # 原地逆时针转一圈
            m.angular.z = 1.0
        elif t < 5.0:            # 前进 0.6 m
            m.linear.x = 0.3
        elif t < 7.0:            # 左转约 170°
            m.angular.z = -1.5
        elif t < 9.0:            # 再前进 0.6 m
            m.linear.x = 0.3
        elif t < 11.0:           # 转回来
            m.angular.z = 1.5
        elif t < 13.0:           # 后退
            m.linear.x = -0.3
        elif t < 15.0:           # 原地转
            m.angular.z = 1.2
        else:                    # 缓缓前进
            m.linear.x = 0.2
        self.pub.publish(m)


def main():
    rclpy.init()
    node = Drive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
