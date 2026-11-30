// =============================================================================
// 题目 2：动态广播（Dynamic TF Broadcaster）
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
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include "turtlesim/msg/pose.hpp"

class DynamicTfBroadcaster : public rclcpp::Node
{
public:
  DynamicTfBroadcaster()
  : Node("dynamic_tf_broadcaster")
  {
    // 动态广播用 TransformBroadcaster（不是 Static 那个），
    // 它发到普通话题 /tf 上，每来一条位姿就发一条变换，QoS 是 volatile。
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    // 每收到一条位姿消息，就调用一次 on_pose()
    pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
      "/turtle1/pose", 10,
      std::bind(&DynamicTfBroadcaster::on_pose, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "已订阅 /turtle1/pose，等待小乌龟位姿……");
  }

private:
  // 回调：把 turtlesim 的 Pose 翻译成 TF 的 TransformStamped
  void on_pose(const turtlesim::msg::Pose::SharedPtr msg)
  {
    geometry_msgs::msg::TransformStamped t;

    // Pose 消息本身没有 header，所以时间戳用当前时刻
    t.header.stamp = this->get_clock()->now();

    // 父 = world（turtlesim 的世界坐标系，原点在左下角），子 = turtle1
    t.header.frame_id = "world";
    t.child_frame_id = "turtle1";

    // 平移：乌龟的 x / y，z 恒为 0（地面上的二维世界）
    t.transform.translation.x = msg->x;
    t.transform.translation.y = msg->y;
    t.transform.translation.z = 0.0;

    // 旋转：theta 就是乌龟的朝向角（弧度，0 表示朝 +x，逆时针为正）
    // 二维平面绕 z 轴转，所以只有 yaw 分量
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, msg->theta);
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    tf_broadcaster_->sendTransform(t);

    // 这个话题频率很高（约 62 Hz），不要每条都打印，否则刷屏
    ++count_;
    if (count_ == 1 || count_ % 100 == 0) {
      RCLCPP_INFO(this->get_logger(),
        "world -> turtle1 : x=%.2f y=%.2f theta=%.2f rad （第 %ld 帧）",
        msg->x, msg->y, msg->theta, count_);
    }
  }

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
  long count_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DynamicTfBroadcaster>());
  rclcpp::shutdown();
  return 0;
}
