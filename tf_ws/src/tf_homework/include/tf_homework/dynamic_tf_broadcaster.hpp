// =============================================================================
// 题目 2：动态广播（Dynamic TF Broadcaster）—— 类声明
//
// 任务：订阅小乌龟的位姿 /turtle1/pose，把它的位置和朝向实时发布成
//       一条 world -> turtle1 的动态边。
//
// 数据流：turtlesim_node --(/turtle1/pose)--> 本节点 --(/tf)--> RViz
//
// 运行：先 ros2 run turtlesim turtlesim_node
//       再 ros2 run tf_homework dynamic_tf_broadcaster
//       再用 ros2 run turtlesim turtle_teleop_key 控制乌龟
// =============================================================================
#ifndef TF_HOMEWORK__DYNAMIC_TF_BROADCASTER_HPP_
#define TF_HOMEWORK__DYNAMIC_TF_BROADCASTER_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "turtlesim/msg/pose.hpp"

class DynamicTfBroadcaster : public rclcpp::Node
{
public:
  // 构造函数里创建广播器并订阅 /turtle1/pose
  DynamicTfBroadcaster();

private:
  // 每收到一条位姿就发一条 world -> turtle1
  void on_pose(const turtlesim::msg::Pose::SharedPtr msg);

  // 动态广播器：每帧都发，走普通话题 /tf
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // 小乌龟位姿订阅者
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;

  // 收到多少帧了（只用来节流打印，不然 62 Hz 会刷屏）
  long count_ = 0;
};

#endif  // TF_HOMEWORK__DYNAMIC_TF_BROADCASTER_HPP_
