// =============================================================================
// 题目 1：静态广播（Static TF Broadcaster）
//
// 任务：写一个静态广播节点，雷达装在相对中心「前 0.35 m、高 0.18 m、倾斜 10°」
//       的位置，发布一条 base_link -> laser 的边。
//
// 数据流：本节点 --(/tf_static, transient_local)--> tf2 缓冲区 / RViz / tf2_echo
//
// 运行：ros2 run tf_homework static_tf_broadcaster
// 验证：ros2 run tf2_ros tf2_echo base_link laser
// =============================================================================
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/static_transform_broadcaster.h"

class StaticTfBroadcaster : public rclcpp::Node
{
public:
  StaticTfBroadcaster()
  : Node("static_tf_broadcaster")
  {
    // StaticTransformBroadcaster 会把消息发到 /tf_static 话题上，
    // 并且使用 transient_local（闩锁）QoS：
    //   -> 它只发一次，但之后才启动的节点（rviz2、tf2_echo）也能收到。
    // 前提是本节点进程不能退出，否则消息就没了，所以 main 里要 spin。
    tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    publish_static_transform();
  }

private:
  void publish_static_transform()
  {
    // ---- 1. 填表头：谁是谁的父 / 子 ----
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->get_clock()->now();
    t.header.frame_id = "base_link";   // 父坐标系（参考系）
    t.child_frame_id = "laser";        // 子坐标系（被描述的那个）

    // ---- 2. 平移：前 0.35 m、高 0.18 m、左右不偏 ----
    t.transform.translation.x = 0.35;
    t.transform.translation.y = 0.00;
    t.transform.translation.z = 0.18;

    // ---- 3. 旋转：10° 转成弧度 = 0.1745，绕 y 轴（俯仰）----
    // 注意：tf 里角度一律用「弧度」，0.1745 就是 10°，不要写 10。
    tf2::Quaternion q;
    q.setRPY(0.0, 0.1745, 0.0);        // RPY = 横滚/俯仰/偏航
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    // ---- 4. 发出去 ----
    tf_broadcaster_->sendTransform(t);

    RCLCPP_INFO(this->get_logger(), "静态变换已发布：%s -> %s",
      t.header.frame_id.c_str(), t.child_frame_id.c_str());
    RCLCPP_INFO(this->get_logger(), "  translation = (%.2f, %.2f, %.2f) m",
      t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
    RCLCPP_INFO(this->get_logger(), "  rotation    = (%.4f, %.4f, %.4f, %.4f)",
      t.transform.rotation.x, t.transform.rotation.y,
      t.transform.rotation.z, t.transform.rotation.w);
  }

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<StaticTfBroadcaster>();
  RCLCPP_INFO(node->get_logger(), "节点已启动，等待 Ctrl+C 退出（静态变换只发一次，节点必须活着）");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
