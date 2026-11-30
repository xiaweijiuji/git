// =============================================================================
// 题目 1：静态广播（Static TF Broadcaster）—— 类声明
//
// 任务：写一个静态广播节点，雷达装在相对中心「前 0.35 m、高 0.18 m、倾斜 10°」
//       的位置，发布一条 base_link -> laser 的边。
//
// 数据流：本节点 --(/tf_static, transient_local)--> tf2 缓冲区 / RViz / tf2_echo
//
// 运行：ros2 run tf_homework static_tf_broadcaster
// 验证：ros2 run tf2_ros tf2_echo base_link laser
// =============================================================================
#ifndef TF_HOMEWORK__STATIC_TF_BROADCASTER_HPP_
#define TF_HOMEWORK__STATIC_TF_BROADCASTER_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/static_transform_broadcaster.h"

class StaticTfBroadcaster : public rclcpp::Node
{
public:
  // 构造函数里创建广播器，并把这条静态边发出去
  StaticTfBroadcaster();

private:
  // 拼出 base_link -> laser 的变换并发布
  void publish_static_transform();

  // 静态广播器：只发一次，走 /tf_static（transient_local）
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
};

#endif  // TF_HOMEWORK__STATIC_TF_BROADCASTER_HPP_
