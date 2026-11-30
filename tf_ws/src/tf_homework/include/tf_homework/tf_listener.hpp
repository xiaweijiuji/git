// =============================================================================
// 题目 3：监听器（TF Listener）—— 类声明
//
// 任务：每秒打印一次 base_link -> laser 的平移和旋转（需要先启动题目 1 的节点）。
//       还要分清哪个是 source、哪个是 target。
//
// 关于 source / target（最容易搞混的地方）：
//   lookupTransform(target_frame, source_frame, time)
//   意思是「把 source 坐标系里的数据换算到 target 坐标系下」，
//   得到的变换 = source 在 target 中的位姿。
//
//   本次要打印的是「laser 相对 base_link 的位置」，
//   所以：target = base_link（参照系，站在它身上看），
//         source = laser（被定位的那个）。
//
// 运行：ros2 run tf_homework tf_listener
// =============================================================================
#ifndef TF_HOMEWORK__TF_LISTENER_HPP_
#define TF_HOMEWORK__TF_LISTENER_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class TfListener : public rclcpp::Node
{
public:
  // 构造函数里建缓冲区、监听器，并起一个 1 s 的定时器
  TfListener();

private:
  // 定时器回调：查询一次并打印
  void on_timer();

  // 缓冲区：存最近收到的所有变换，查询就是查它
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

  // 监听器：把 /tf 和 /tf_static 的数据灌进上面的缓冲区
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // 每秒触发一次的定时器
  rclcpp::TimerBase::SharedPtr timer_;
};

#endif  // TF_HOMEWORK__TF_LISTENER_HPP_
