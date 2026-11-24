#include "easy_sm_ros/ros_logger.hpp"

#include <stdexcept>
#include <utility>

#include "rclcpp/logging.hpp"

namespace easy_sm {
namespace ros {

namespace {

// 从节点日志接口安全提取 ROS 日志器对象的辅助函数
rclcpp::Logger extractLoggerOrThrow(
    const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr&
        node_logging) {
  if (!node_logging) {
    throw std::invalid_argument(
        "NodeLoggingInterface pointer must not be null");
  }
  return node_logging->get_logger();
}

}  // 结束匿名命名空间

// 使用已有 ROS 日志器对象构造日志适配器
RosLogger::RosLogger(rclcpp::Logger logger) : logger_(std::move(logger)) {}

// 从节点日志接口构造日志适配器
RosLogger::RosLogger(
    const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr& node_logging)
    : RosLogger(extractLoggerOrThrow(node_logging)) {}

// 从统一节点接口集合构造日志适配器
RosLogger::RosLogger(const RosNodeInterfaces& interfaces)
    : RosLogger(interfaces.node_logging) {}

// 从普通 rclcpp::Node 共享指针构造日志适配器
RosLogger::RosLogger(const rclcpp::Node::SharedPtr& node)
    : RosLogger(RosNodeInterfaces(node)) {}

// 从生命周期节点 LifecycleNode 共享指针构造日志适配器
RosLogger::RosLogger(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node)
    : RosLogger(RosNodeInterfaces(node)) {}

// 输出调试级别日志，使用固定格式化串防止格式化字符串注入
void RosLogger::debug(const std::string& msg) {
  RCLCPP_DEBUG(logger_, "%s", msg.c_str());
}

// 输出常规信息级别日志，使用固定格式化串防止格式化字符串注入
void RosLogger::info(const std::string& msg) {
  RCLCPP_INFO(logger_, "%s", msg.c_str());
}

// 输出警告级别日志，使用固定格式化串防止格式化字符串注入
void RosLogger::warn(const std::string& msg) {
  RCLCPP_WARN(logger_, "%s", msg.c_str());
}

// 输出错误级别日志，使用固定格式化串防止格式化字符串注入
void RosLogger::error(const std::string& msg) {
  RCLCPP_ERROR(logger_, "%s", msg.c_str());
}

// 获取底层 ROS 日志器副本
rclcpp::Logger RosLogger::rosLogger() const noexcept { return logger_; }

}  // 结束 ros 命名空间
}  // 结束 easy_sm 命名空间
