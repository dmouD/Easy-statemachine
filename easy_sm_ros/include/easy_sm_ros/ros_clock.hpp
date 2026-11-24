#pragma once

#include <cstdint>
#include <mutex>

#include "easy_sm/core/clock.hpp"
#include "easy_sm_ros/ros_node_interfaces.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_interfaces/node_clock_interface.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace easy_sm {
namespace ros {

// 桥接 rclcpp::Clock 的单调安全时钟适配器，支持 use_sim_time 仿真时间与回退钳位
class RosClock : public easy_sm::core::IClock {
 public:
  // 使用已有 ROS 时钟指针构造时钟适配器，空指针时抛出 std::invalid_argument
  explicit RosClock(rclcpp::Clock::SharedPtr clock);

  // 从节点时钟接口构造时钟适配器，接口或内部时钟为空时抛出 std::invalid_argument
  explicit RosClock(
      const rclcpp::node_interfaces::NodeClockInterface::SharedPtr& node_clock);

  // 从统一节点接口集合构造时钟适配器
  explicit RosClock(const RosNodeInterfaces& interfaces);

  // 从普通 rclcpp::Node 共享指针构造时钟适配器
  explicit RosClock(const rclcpp::Node::SharedPtr& node);

  // 从生命周期节点 LifecycleNode 共享指针构造时钟适配器
  explicit RosClock(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node);

  // 获取当前单调非递减时间点，兼容 /clock 缺失返回零时间及倒退跳变防护
  easy_sm::core::TimePoint now() const override;

  // 获取底层 ROS 时钟共享指针
  rclcpp::Clock::SharedPtr rosClock() const noexcept;

 private:
  // 底层 ROS 时钟实例指针
  rclcpp::Clock::SharedPtr clock_;

  // 保护单调高水位记录的线程安全互斥锁
  mutable std::mutex mutex_;

  // 已观测到的最大非负纳秒时间戳，用于防止时钟回退造成超时与耗时异常
  mutable std::int64_t last_ns_{0};

  // 标记是否已采样过至少一次时钟值
  mutable bool has_last_{false};
};

}  // 结束 ros 命名空间
}  // 结束 easy_sm 命名空间
