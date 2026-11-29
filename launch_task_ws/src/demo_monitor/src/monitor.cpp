// monitor: 被 launch 事件链"唤醒"的旁观者节点。
//   1) 启动时打印一条醒目的 banner（含 pid），证明它确实是被事件链启动的；
//   2) 订阅 topic，把收到的每条消息追加写入 monitor_log.txt（可用参数 log_path 改）；
//   3) 捕获 SIGINT，在被关闭时打印一条 graceful 日志，然后以退出码 0 正常结束。
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
constexpr const char * kTopic = "chatter";   // 可被 launch remapping 覆盖
constexpr size_t kQueueDepth = 10;

// 信号处理器里只能做 async-signal-safe 的事：这里只翻转一个标志位。
volatile std::sig_atomic_t g_shutdown_requested = 0;

void on_sigint(int /*signum*/)
{
  g_shutdown_requested = 1;
}
}  // namespace

class Monitor : public rclcpp::Node
{
public:
  Monitor()
  : Node("monitor"), received_(0)
  {
    log_path_ = this->declare_parameter<std::string>("log_path", "monitor_log.txt");
    open_log();

    subscription_ = this->create_subscription<std_msgs::msg::String>(
      kTopic, kQueueDepth, std::bind(&Monitor::on_message, this, std::placeholders::_1));

    // 100 ms 轮询标志位：信号处理本身不碰日志/ROS，避免在信号上下文里做事。
    ticker_ = this->create_wall_timer(
      std::chrono::milliseconds(100), std::bind(&Monitor::check_shutdown, this));

    RCLCPP_INFO(
      this->get_logger(),
      "[monitor] started, pid=%d, topic='%s', log='%s'",
      static_cast<int>(::getpid()), subscription_->get_topic_name(), log_abs_path_.c_str());
  }

  ~Monitor() override
  {
    if (log_.is_open()) {
      log_.flush();
      log_.close();
    }
  }

private:
  void open_log()
  {
    log_abs_path_ = std::filesystem::absolute(log_path_).string();
    log_.open(log_path_, std::ios::out | std::ios::app);
    if (!log_.is_open()) {
      throw std::runtime_error("cannot open monitor log file: " + log_abs_path_);
    }
    RCLCPP_INFO(this->get_logger(), "[monitor] appending to '%s'", log_abs_path_.c_str());
  }

  void on_message(const std_msgs::msg::String::SharedPtr msg)
  {
    // 每条消息一行，立刻 flush：即使进程被强杀，落盘内容也可验证。
    log_ << "msg#" << received_ << ": '" << msg->data << "'\n";
    log_.flush();
    ++received_;
    RCLCPP_INFO(
      this->get_logger(), "[monitor] logged msg#%d '%s' to %s",
      received_ - 1, msg->data.c_str(), log_abs_path_.c_str());
  }

  void check_shutdown()
  {
    if (g_shutdown_requested == 0) {
      return;
    }
    RCLCPP_INFO(
      this->get_logger(),
      "[monitor] shutting down gracefully (SIGINT received, %d messages logged)", received_);
    if (log_.is_open()) {
      log_.flush();
      log_.close();
    }
    rclcpp::shutdown();   // 让 main 里的 spin() 返回，进程以 0 退出
  }

  std::string log_path_;
  std::string log_abs_path_;
  std::ofstream log_;
  int received_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr ticker_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // 覆盖 rclcpp 默认的 SIGINT 处理器：由我们自己决定"优雅退出"的时机与日志。
  std::signal(SIGINT, on_sigint);
  auto node = std::make_shared<Monitor>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
