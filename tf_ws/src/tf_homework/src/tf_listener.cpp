// =============================================================================
// 题目 3：监听器（TF Listener）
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
#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;

class TfListener : public rclcpp::Node
{
public:
  TfListener()
  : Node("tf_listener")
  {
    // 1) 缓冲区：保存最近一段时间内收到的所有变换
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());

    // 2) 监听器：把 /tf 和 /tf_static 的话题数据灌进上面的 buffer
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 3) 定时器：每 1 秒触发一次查询
    timer_ = this->create_wall_timer(1s, std::bind(&TfListener::on_timer, this));

    RCLCPP_INFO(this->get_logger(), "监听器已启动，每秒查询一次 base_link -> laser");
  }

private:
  void on_timer()
  {
    geometry_msgs::msg::TransformStamped t;
    try {
      // tf2::TimePointZero = 「拿当前能拿到的最新值」，
      // 不用自己算时间戳，也不会因为时间戳对不上而报 Extrapolation 错误。
      t = tf_buffer_->lookupTransform("base_link", "laser", tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "查询失败：%s", ex.what());
      RCLCPP_WARN(this->get_logger(), "请先启动题目 1 的 static_tf_broadcaster");
      return;
    }

    const auto & tr = t.transform.translation;
    const auto & ro = t.transform.rotation;

    // 四元数看不出角度，顺手转成 RPY（单位：度）方便人看
    tf2::Quaternion q(ro.x, ro.y, ro.z, ro.w);
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    RCLCPP_INFO(this->get_logger(),
      "base_link -> laser | translation: (%.3f, %.3f, %.3f) m | "
      "rotation: (%.5f, %.5f, %.5f, %.5f) | rpy(deg): (%.2f, %.2f, %.2f)",
      tr.x, tr.y, tr.z, ro.x, ro.y, ro.z, ro.w,
      roll * 180.0 / M_PI, pitch * 180.0 / M_PI, yaw * 180.0 / M_PI);
  }

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TfListener>());
  rclcpp::shutdown();
  return 0;
}
