#include "easy_sm_ros/ros_clock.hpp"

#include <chrono>
#include <ratio>
#include <stdexcept>
#include <utility>

namespace easy_sm {
namespace ros {

namespace {

// 从节点时钟接口安全提取非空 ROS 时钟指针的辅助函数
rclcpp::Clock::SharedPtr extractClockOrThrow(
    const rclcpp::node_interfaces::NodeClockInterface::SharedPtr& node_clock) {
  if (!node_clock) {
    throw std::invalid_argument("NodeClockInterface pointer must not be null");
  }
  // 从节点时钟接口读取底层时钟对象
  rclcpp::Clock::SharedPtr clk = node_clock->get_clock();
  if (!clk) {
    throw std::invalid_argument("Node clock pointer must not be null");
  }
  return clk;
}

}  // 结束匿名命名空间

// 使用已有 ROS 时钟指针构造时钟适配器
RosClock::RosClock(rclcpp::Clock::SharedPtr clock)
    : clock_(std::move(clock)) {
  if (!clock_) {
    throw std::invalid_argument("ROS clock pointer must not be null");
  }
}

// 从节点时钟接口构造时钟适配器
RosClock::RosClock(
    const rclcpp::node_interfaces::NodeClockInterface::SharedPtr& node_clock)
    : RosClock(extractClockOrThrow(node_clock)) {}

// 从统一节点接口集合构造时钟适配器
RosClock::RosClock(const RosNodeInterfaces& interfaces)
    : RosClock(interfaces.node_clock) {}

// 从普通 rclcpp::Node 共享指针构造时钟适配器
RosClock::RosClock(const rclcpp::Node::SharedPtr& node)
    : RosClock(RosNodeInterfaces(node)) {}

// 从生命周期节点 LifecycleNode 共享指针构造时钟适配器
RosClock::RosClock(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node)
    : RosClock(RosNodeInterfaces(node)) {}

// 获取当前单调非递减时间点
easy_sm::core::TimePoint RosClock::now() const {
  // 在锁外读取 ROS 时钟，避免与 rclcpp::Clock 内部锁形成锁序耦合
  const std::int64_t raw_ns = clock_->now().nanoseconds();
  // 将负值或未启动 /clock 的零值统一钳位为非负纳秒，防止下溢
  const std::int64_t safe_ns = (raw_ns > 0) ? raw_ns : 0;

  // 经高水位钳位后的单调纳秒值
  std::int64_t monotonic_ns = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_last_ || safe_ns > last_ns_) {
      last_ns_ = safe_ns;
      has_last_ = true;
    }
    monotonic_ns = last_ns_;
  }

  // 编译期判断 steady_clock 周期是否细于纳秒，防止整数转换溢出
  constexpr bool is_finer_than_ns =
      std::ratio_less<easy_sm::core::Duration::period, std::nano>::value;
  // 限幅后的安全纳秒计数
  std::int64_t clamped_ns = monotonic_ns;
  if (is_finer_than_ns) {
    // 核心 Duration 可表示的最大纳秒上限
    const std::int64_t max_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            easy_sm::core::Duration::max())
            .count();
    if (clamped_ns > max_ns) {
      clamped_ns = max_ns;
    }
  }

  // 转换后的核心状态机时间间隔对象
  const easy_sm::core::Duration dur =
      std::chrono::duration_cast<easy_sm::core::Duration>(
          std::chrono::nanoseconds(clamped_ns));
  return easy_sm::core::TimePoint(dur);
}

// 获取底层 ROS 时钟共享指针
rclcpp::Clock::SharedPtr RosClock::rosClock() const noexcept { return clock_; }

}  // 结束 ros 命名空间
}  // 结束 easy_sm 命名空间
