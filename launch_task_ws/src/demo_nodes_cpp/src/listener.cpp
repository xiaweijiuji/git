// listener: 订阅 "chatter" 并用 RCLCPP_INFO 打印收到的每条消息。
// 它自身永远不会主动退出——退出完全由 launch 的事件链（SIGINT）决定。
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
constexpr const char * kTopic = "chatter";   // 可被 launch remapping 覆盖
constexpr size_t kQueueDepth = 10;
}  // namespace

class Listener : public rclcpp::Node
{
public:
  Listener()
  : Node("listener")
  {
    subscription_ = this->create_subscription<std_msgs::msg::String>(
      kTopic, kQueueDepth, std::bind(&Listener::on_message, this, std::placeholders::_1));
    RCLCPP_INFO(
      this->get_logger(), "listener up: waiting on '%s' (never exits on its own)", kTopic);
  }

  // 主循环退出后补一条日志，方便在终端里确认"它是被 launch 关掉的"。
  void report_shutdown() const
  {
    RCLCPP_INFO(this->get_logger(), "listener received SIGINT from launch, exiting gracefully");
  }

private:
  void on_message(const std_msgs::msg::String::SharedPtr msg)
  {
    RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg->data.c_str());
  }

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Listener>();
  rclcpp::spin(node);        // 只有 context 被 shutdown（SIGINT / launch 事件）时才返回
  node->report_shutdown();
  rclcpp::shutdown();
  return 0;
}
