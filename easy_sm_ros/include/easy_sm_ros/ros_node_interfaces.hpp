#pragma once

#include <stdexcept>

#include "rclcpp/node.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/node_interfaces/node_clock_interface.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rclcpp/node_interfaces/node_logging_interface.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/node_interfaces/node_services_interface.hpp"
#include "rclcpp/node_interfaces/node_timers_interface.hpp"
#include "rclcpp/node_interfaces/node_topics_interface.hpp"
#include "rclcpp/node_interfaces/node_waitables_interface.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace easy_sm {
namespace ros {

// 封装 ROS 2 节点九大核心接口指针集合，统一兼容普通节点与生命周期节点
struct RosNodeInterfaces {
  // 节点基础接口指针，提供节点名称、上下文与回调组管理
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base;

  // 节点时钟接口指针，用于获取支持仿真时间的节点时钟
  rclcpp::node_interfaces::NodeClockInterface::SharedPtr node_clock;

  // 节点图拓扑接口指针，用于查询话题与服务发现信息
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr node_graph;

  // 节点日志接口指针，用于获取节点关联的日志器
  rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr node_logging;

  // 节点参数接口指针，用于声明、读取和监听节点参数
  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr node_parameters;

  // 节点服务接口指针，用于创建服务端与客户端
  rclcpp::node_interfaces::NodeServicesInterface::SharedPtr node_services;

  // 节点定时器接口指针，用于创建与节点时钟绑定的定时器
  rclcpp::node_interfaces::NodeTimersInterface::SharedPtr node_timers;

  // 节点话题接口指针，用于创建发布者与订阅者
  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr node_topics;

  // 节点可等待对象接口指针，用于挂载动作客户端与动作服务端
  rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr node_waitables;

  // 默认构造函数，生成全空接口集合
  RosNodeInterfaces() = default;

  // 从普通 rclcpp::Node 共享指针提取九大节点接口，空指针时抛出 std::invalid_argument
  explicit RosNodeInterfaces(const rclcpp::Node::SharedPtr& node) {
    if (!node) {
      throw std::invalid_argument("Node pointer must not be null");
    }
    node_base = node->get_node_base_interface();
    node_clock = node->get_node_clock_interface();
    node_graph = node->get_node_graph_interface();
    node_logging = node->get_node_logging_interface();
    node_parameters = node->get_node_parameters_interface();
    node_services = node->get_node_services_interface();
    node_timers = node->get_node_timers_interface();
    node_topics = node->get_node_topics_interface();
    node_waitables = node->get_node_waitables_interface();
  }

  // 从生命周期节点 LifecycleNode 共享指针提取九大节点接口，空指针时抛出 std::invalid_argument
  explicit RosNodeInterfaces(
      const rclcpp_lifecycle::LifecycleNode::SharedPtr& node) {
    if (!node) {
      throw std::invalid_argument("LifecycleNode pointer must not be null");
    }
    node_base = node->get_node_base_interface();
    node_clock = node->get_node_clock_interface();
    node_graph = node->get_node_graph_interface();
    node_logging = node->get_node_logging_interface();
    node_parameters = node->get_node_parameters_interface();
    node_services = node->get_node_services_interface();
    node_timers = node->get_node_timers_interface();
    node_topics = node->get_node_topics_interface();
    node_waitables = node->get_node_waitables_interface();
  }

  // 检查九大核心节点接口指针是否全部有效
  bool isValid() const noexcept {
    return node_base && node_clock && node_graph && node_logging &&
           node_parameters && node_services && node_timers && node_topics &&
           node_waitables;
  }

  // 获取节点基础接口，适配 rclcpp 标准创建函数约束
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr
  get_node_base_interface() const noexcept {
    return node_base;
  }

  // 获取节点时钟接口，适配 rclcpp 标准创建函数约束
  rclcpp::node_interfaces::NodeClockInterface::SharedPtr
  get_node_clock_interface() const noexcept {
    return node_clock;
  }

  // 获取节点图拓扑接口，适配 rclcpp 标准创建函数约束
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr
  get_node_graph_interface() const noexcept {
    return node_graph;
  }

  // 获取节点日志接口，适配 rclcpp 标准创建函数约束
  rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr
  get_node_logging_interface() const noexcept {
    return node_logging;
  }

  // 获取节点参数接口，适配 rclcpp 标准创建函数约束
  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr
  get_node_parameters_interface() const noexcept {
    return node_parameters;
  }

  // 获取节点服务接口，适配 rclcpp 标准创建函数约束
  rclcpp::node_interfaces::NodeServicesInterface::SharedPtr
  get_node_services_interface() const noexcept {
    return node_services;
  }

  // 获取节点定时器接口，适配 rclcpp 标准创建函数约束
  rclcpp::node_interfaces::NodeTimersInterface::SharedPtr
  get_node_timers_interface() const noexcept {
    return node_timers;
  }

  // 获取节点话题接口，适配 rclcpp 标准创建函数约束
  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr
  get_node_topics_interface() const noexcept {
    return node_topics;
  }

  // 获取节点可等待对象接口，适配 rclcpp_action 标准创建函数约束
  rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr
  get_node_waitables_interface() const noexcept {
    return node_waitables;
  }
};

}  // 结束 ros 命名空间
}  // 结束 easy_sm 命名空间
