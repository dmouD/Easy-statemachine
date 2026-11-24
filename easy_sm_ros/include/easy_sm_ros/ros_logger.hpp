#pragma once

#include <string>

#include "easy_sm/core/logger.hpp"
#include "easy_sm_ros/ros_node_interfaces.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_interfaces/node_logging_interface.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace easy_sm {
namespace ros {

// 桥接 rclcpp::Logger 的线程安全且防格式化注入日志适配器
class RosLogger : public easy_sm::core::ILogger {
 public:
  // 使用已有 ROS 日志器对象构造日志适配器
  explicit RosLogger(rclcpp::Logger logger);

  // 从节点日志接口构造日志适配器，空指针时抛出 std::invalid_argument
  explicit RosLogger(
      const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr&
          node_logging);

  // 从统一节点接口集合构造日志适配器
  explicit RosLogger(const RosNodeInterfaces& interfaces);

  // 从普通 rclcpp::Node 共享指针构造日志适配器
  explicit RosLogger(const rclcpp::Node::SharedPtr& node);

  // 从生命周期节点 LifecycleNode 共享指针构造日志适配器
  explicit RosLogger(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node);

  // 输出调试级别日志
  void debug(const std::string& msg) override;

  // 输出常规信息级别日志
  void info(const std::string& msg) override;

  // 输出警告级别日志
  void warn(const std::string& msg) override;

  // 输出错误级别日志
  void error(const std::string& msg) override;

  // 获取底层 ROS 日志器副本
  rclcpp::Logger rosLogger() const noexcept;

 private:
  // 底层 ROS 日志器对象
  rclcpp::Logger logger_;
};

}  // 结束 ros 命名空间
}  // 结束 easy_sm 命名空间
