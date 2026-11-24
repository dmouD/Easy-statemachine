#pragma once

#include <stdexcept>
#include <utility>

#include "easy_sm/core/state.hpp"
#include "easy_sm_ros/ros_node_interfaces.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace easy_sm {
namespace ros {

// 面向 ROS 2 任务的状态基类，在 StateBase 基础上注入统一节点接口与常用便捷访问器
class RosStateBase : public easy_sm::core::StateBase {
 public:
  // 使用状态标识与统一节点接口集合构造 ROS 状态基类，接口无效时抛出 std::invalid_argument
  RosStateBase(easy_sm::core::StateId id, RosNodeInterfaces interfaces)
      : easy_sm::core::StateBase(std::move(id)),
        interfaces_(std::move(interfaces)) {
    if (!interfaces_.isValid()) {
      throw std::invalid_argument(
          "RosNodeInterfaces must contain valid node interfaces");
    }
  }

  // 使用状态标识与普通 ROS 节点共享指针构造 ROS 状态基类
  RosStateBase(easy_sm::core::StateId id, const rclcpp::Node::SharedPtr& node)
      : RosStateBase(std::move(id), RosNodeInterfaces(node)) {}

  // 使用状态标识与生命周期节点共享指针构造 ROS 状态基类
  RosStateBase(easy_sm::core::StateId id,
               const rclcpp_lifecycle::LifecycleNode::SharedPtr& node)
      : RosStateBase(std::move(id), RosNodeInterfaces(node)) {}

  // 默认虚析构函数
  ~RosStateBase() override = default;

  // 获取节点九大核心接口集合只读引用
  const RosNodeInterfaces& nodeInterfaces() const noexcept {
    return interfaces_;
  }

  // 获取节点接口集合的便捷别名引用
  const RosNodeInterfaces& node() const noexcept { return interfaces_; }

  // 获取当前关联节点的 ROS 日志器
  rclcpp::Logger logger() const { return interfaces_.node_logging->get_logger(); }

  // 获取当前关联节点的 ROS 时钟指针
  rclcpp::Clock::SharedPtr rosClock() const {
    return interfaces_.node_clock->get_clock();
  }

 private:
  // 保存的 ROS 2 节点核心接口集合
  RosNodeInterfaces interfaces_;
};

}  // 结束 ros 命名空间
}  // 结束 easy_sm 命名空间
