// monitor: 被 launch 事件链"唤醒"的旁观者节点。
//   1) 启动时打印一条醒目的 banner（含 pid），证明它确实是被事件链启动的；
//   2) 订阅 topic，把收到的每条消息追加写入 monitor_log.txt（可用参数 log_path 改）；
//   3) 满足任一条件就主动 rclcpp::shutdown() 并正常返回（退出码 0）：
//        · 启动后运行满 15 秒（补充说明二选一，本项目选这条）
//        · 捕获到 SIGINT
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
// 补充说明给的二选一：启动满 15 秒自动退出。本项目选这条（不依赖是否收到消息）。
constexpr auto kAutoExitAfter = std::chrono::seconds(15);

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
  : Node("monitor"), received_(0), start_(std::chrono::steady_clock::now())
  {
    log_path_ = this->declare_parameter<std::string>("log_path", "monitor_log.txt");
    open_log();

    subscription_ = this->create_subscription<std_msgs::msg::String>(
      kTopic, kQueueDepth, std::bind(&Monitor::on_message, this, std::placeholders::_1));

    // 100 ms 轮询：既看 SIGINT 标志位，也看"15 秒寿命"是否到点。
    ticker_ = this->create_wall_timer(
      std::chrono::milliseconds(100), std::bind(&Monitor::check_shutdown, this));

    RCLCPP_INFO(
      this->get_logger(),
      "[monitor] started, pid=%d, topic='%s', log='%s'",
      static_cast<int>(::getpid()), subscription_->get_topic_name(), log_abs_path_.c_str());
    RCLCPP_INFO(
      this->get_logger(),
      "[monitor] exit policy: %d s lifetime or SIGINT, whichever comes first",
      static_cast<int>(kAutoExitAfter.count()));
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
    if (g_shutdown_requested != 0) {
      shutdown_gracefully("SIGINT received");
      return;
    }
    // 补充说明：monitor 必须能自己退出。到点就走，不等消息、不等 launch 来关。
    if (std::chrono::steady_clock::now() - start_ >= kAutoExitAfter) {
      shutdown_gracefully("15 s lifetime reached");
    }
  }

  void shutdown_gracefully(const char * reason)
  {
    if (shutting_down_) {
      return;   // 两条退出路径可能同时命中，只走一次
    }
    shutting_down_ = true;
    RCLCPP_INFO(
      this->get_logger(),
      "[monitor] shutting down gracefully (%s, %d messages logged)", reason, received_);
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
  std::chrono::steady_clock::time_point start_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr ticker_;
  bool shutting_down_{false};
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
