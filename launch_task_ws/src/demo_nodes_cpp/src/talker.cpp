// talker: 以 1 Hz 向 "chatter" 发布 "hello <计数>"，发布满 10 条后调用
// rclcpp::shutdown() 让 spin() 返回，main 正常 return 0（进程退出码 0）。
#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
// 这些常量把"任务要求"写成数据，改动需求时只改这里。
constexpr int kTotalMessages = 10;                                // 发布满 10 条后退出
constexpr auto kPublishPeriod = std::chrono::milliseconds(1000);   // 1 Hz
constexpr const char * kTopic = "chatter";                         // 可被 launch remapping 覆盖
}  // namespace

class Talker : public rclcpp::Node
{
public:
  Talker()
  : Node("talker"), count_(0)
  {
    publisher_ = this->create_publisher<std_msgs::msg::String>(kTopic, 10);
    timer_ = this->create_wall_timer(kPublishPeriod, std::bind(&Talker::publish_once, this));
    RCLCPP_INFO(
      this->get_logger(), "talker up: will publish %d messages on '%s' at 1 Hz",
      kTotalMessages, kTopic);
  }

private:
  void publish_once()
  {
    std_msgs::msg::String message;
    message.data = "hello " + std::to_string(count_);
    RCLCPP_INFO(this->get_logger(), "publishing: '%s'", message.data.c_str());
    publisher_->publish(message);
    ++count_;

    // 计数到 10 就主动收尾：先停掉定时器，再让整个 context 退出。
    if (count_ >= kTotalMessages) {
      timer_->cancel();
      RCLCPP_INFO(
        this->get_logger(), "published %d messages, shutting down with exit code 0", count_);
      rclcpp::shutdown();
    }
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  int count_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Talker>();
  rclcpp::spin(node);   // 收到 shutdown 后返回
  rclcpp::shutdown();   // 幂等，保证 context 干净
  return 0;             // 退出码 0：launch 的 OnProcessExit 才能看到正常退出
}
