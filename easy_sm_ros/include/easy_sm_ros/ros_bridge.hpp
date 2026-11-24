#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/state_machine.hpp"
#include "easy_sm/core/types.hpp"
#include "easy_sm_msgs/msg/key_value.hpp"
#include "easy_sm_msgs/msg/state_info.hpp"
#include "easy_sm_msgs/msg/state_machine_status.hpp"
#include "easy_sm_msgs/msg/transition_event.hpp"
#include "easy_sm_ros/ros_node_interfaces.hpp"
#include "rclcpp/callback_group.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace easy_sm {
namespace ros {

// ROS 2 状态机桥接器配置选项结构体
struct BridgeOptions {
  // 周期驱动 tick 定时器频率（Hz，<= 0 表示禁用自动定时 tick）
  double tick_rate_hz{20.0};

  // 状态快照话题周期发布频率（Hz，<= 0 表示仅在转移或显式调用时发布）
  double status_publish_rate_hz{5.0};

  // ROS 2 话题、服务与 Action 名称前缀（默认 "~/" 表示节点私有命名空间）
  std::string namespace_prefix{"~/"};

  // 是否为定时器、服务与 Action Server 自动创建隔离回调组
  bool use_separate_callback_groups{true};

  // 可选自定义 tick 定时器回调组（为空且启用隔离时自动创建 MutuallyExclusive）
  rclcpp::CallbackGroup::SharedPtr tick_callback_group;

  // 可选自定义服务回调组（为空且启用隔离时自动创建 Reentrant）
  rclcpp::CallbackGroup::SharedPtr service_callback_group;

  // 可选自定义 Action Server 回调组（为空且启用隔离时自动创建 Reentrant）
  rclcpp::CallbackGroup::SharedPtr action_callback_group;

  // 挂载到 LifecycleNode 时是否自动绑定生命周期回调
  bool auto_bind_lifecycle{true};

  // ExecuteTask 被客户端取消时可选切换回的空闲目标状态（为空时不触发自动切换）
  std::string cancel_fallback_state;
};

// 将 ROS KeyValue 列表解析并写入黑板（严格校验 type_hint 与数值格式，不抛出异常）
bool applyKeyValuesToBlackboard(
    const std::vector<easy_sm_msgs::msg::KeyValue>& key_values,
    easy_sm::core::Blackboard& blackboard,
    std::string* error_message = nullptr);

// 将黑板调试摘要导出为按 key 字典序排列的 KeyValue 列表
std::vector<easy_sm_msgs::msg::KeyValue> blackboardToKeyValues(
    const easy_sm::core::Blackboard& blackboard);

// 组合式 ROS 2 状态机桥接器，支持非侵入式挂载到普通 Node 与 LifecycleNode
class RosStateMachineBridge {
 public:
  // 构造注入 RosClock 与 RosLogger 的核心状态机配置选项
  static easy_sm::core::StateMachineOptions makeStateMachineOptions(
      const RosNodeInterfaces& node_interfaces,
      std::string machine_name = "easy_sm",  // 状态机实例名称
      std::size_t max_event_queue_size = 256,  // 有界事件队列最大容量
      bool allow_direct_task_switch = true);  // 是否允许直接切换任务

  // 基于 rclcpp::Node 创建状态机桥接器（兼容 unique_ptr<StateMachine> 隐式转换）
  RosStateMachineBridge(
      const rclcpp::Node::SharedPtr& node,
      std::shared_ptr<easy_sm::core::StateMachine> state_machine,
      BridgeOptions options = BridgeOptions());

  // 基于 rclcpp_lifecycle::LifecycleNode 创建状态机桥接器
  RosStateMachineBridge(
      const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
      std::shared_ptr<easy_sm::core::StateMachine> state_machine,
      BridgeOptions options = BridgeOptions());

  // 基于抽象节点接口聚合体创建状态机桥接器
  RosStateMachineBridge(
      RosNodeInterfaces node_interfaces,
      std::shared_ptr<easy_sm::core::StateMachine> state_machine,
      BridgeOptions options = BridgeOptions());

  // 禁用拷贝构造函数
  RosStateMachineBridge(const RosStateMachineBridge&) = delete;

  // 禁用拷贝赋值运算符
  RosStateMachineBridge& operator=(const RosStateMachineBridge&) = delete;

  // 析构函数，安全注销观测器、停止定时器并终结未完成外部请求
  ~RosStateMachineBridge();

  // 启动状态机与桥接定时器并立即发布一次状态快照
  easy_sm::core::ErrorCode start();

  // 停止桥接定时器与状态机并发布最新状态快照
  easy_sm::core::ErrorCode stop();

  // 停止并重置状态机，清理桥接挂起任务后发布最新状态快照
  easy_sm::core::ErrorCode reset();

  // 手动触发一次 ~/status 状态快照发布
  void publishStatus();

  // 将 LifecycleNode 的 configure/activate/deactivate/cleanup/shutdown 绑定到桥接器
  void bindLifecycleNode(
      const rclcpp_lifecycle::LifecycleNode::SharedPtr& lifecycle_node);

  // 获取受控核心状态机共享指针
  std::shared_ptr<easy_sm::core::StateMachine> stateMachine() const noexcept;

  // 获取当前桥接器配置选项只读引用
  const BridgeOptions& options() const noexcept;

 private:
  // 内部共享实现结构体，保证异步回调仅持有 weak_ptr<Impl> 避免栈对象悬垂
  class Impl;

  // 指向内部共享实现的指针
  std::shared_ptr<Impl> impl_;
};

}  // 结束 ros 命名空间
}  // 结束 easy_sm 命名空间
