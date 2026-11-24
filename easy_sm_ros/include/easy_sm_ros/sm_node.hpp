#pragma once

#include <memory>

#include "easy_sm/core/state_machine.hpp"
#include "easy_sm_ros/ros_bridge.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"

namespace easy_sm {
namespace ros {

// 开箱即用独立状态机 ROS 2 节点，支持参数配置与内置演示或外部注入状态机挂载
class SmNode : public rclcpp::Node {
 public:
  // 构造独立运行节点并按 ROS 参数初始化桥接器（可选传入外部已构建状态机）
  explicit SmNode(
      const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions(),
      std::shared_ptr<easy_sm::core::StateMachine> custom_state_machine =
          nullptr);

  // 析构函数，自动停止状态机与桥接器
  ~SmNode() override;

  // 获取内部 ROS 2 状态机桥接器引用
  RosStateMachineBridge& bridge() noexcept;

  // 获取受控核心状态机共享指针
  std::shared_ptr<easy_sm::core::StateMachine> stateMachine() const noexcept;

  // 安全停止状态机与桥接器（供节点退出时调用）
  void shutdown();

 private:
  // 受控核心状态机共享指针
  std::shared_ptr<easy_sm::core::StateMachine> state_machine_;

  // 挂载在当前节点上的 ROS 2 状态机桥接器独占指针
  std::unique_ptr<RosStateMachineBridge> bridge_;
};

}  // 结束 ros 命名空间
}  // 结束 easy_sm 命名空间
