#include "easy_sm_ros/sm_node.hpp"

#include <cstdint>
#include <string>
#include <utility>

#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/types.hpp"
#include "easy_sm_ros/ros_node_interfaces.hpp"

namespace easy_sm {
namespace ros {

namespace {

// 从未受 shared_ptr 管理的节点裸指针安全提取九大节点接口（供构造函数内使用）
RosNodeInterfaces extractInterfacesFromThis(rclcpp::Node* node) {
  // 封装好九大接口的聚合结构体
  RosNodeInterfaces interfaces;
  interfaces.node_base = node->get_node_base_interface();
  interfaces.node_clock = node->get_node_clock_interface();
  interfaces.node_graph = node->get_node_graph_interface();
  interfaces.node_logging = node->get_node_logging_interface();
  interfaces.node_parameters = node->get_node_parameters_interface();
  interfaces.node_services = node->get_node_services_interface();
  interfaces.node_timers = node->get_node_timers_interface();
  interfaces.node_topics = node->get_node_topics_interface();
  interfaces.node_waitables = node->get_node_waitables_interface();
  return interfaces;
}

// 构建开箱即用的多任务演示状态机（当外部未注入自定义状态机时使用）
std::shared_ptr<easy_sm::core::StateMachine> buildDefaultDemoStateMachine(
    const RosNodeInterfaces& node_interfaces,
    const std::string& machine_name,
    std::size_t max_event_queue_size) {
  // 构造绑定 ROS 时钟与日志器的核心配置
  const easy_sm::core::StateMachineOptions sm_opts =
      RosStateMachineBridge::makeStateMachineOptions(
          node_interfaces, machine_name, max_event_queue_size, true);

  // 状态机构建器实例
  easy_sm::core::StateMachineBuilder builder(sm_opts);
  builder
      .addLambdaState("idle",
                      [](easy_sm::core::LambdaState& s) {
                        s.onEnter([](easy_sm::core::StateContext& ctx) {
                          ctx.logger().info("SmNode entered state: idle");
                        });
                      })
      .addLambdaState("working",
                      [](easy_sm::core::LambdaState& s) {
                        s.onEnter([](easy_sm::core::StateContext& ctx) {
                          ctx.logger().info("SmNode entered state: working");
                        });
                      })
      .addLambdaState("charging",
                      [](easy_sm::core::LambdaState& s) {
                        s.onEnter([](easy_sm::core::StateContext& ctx) {
                          ctx.logger().info("SmNode entered state: charging");
                        });
                      })
      .addLambdaState("estop",
                      [](easy_sm::core::LambdaState& s) {
                        s.onEnter([](easy_sm::core::StateContext& ctx) {
                          ctx.logger().error("SmNode entered state: estop");
                        });
                      })
      .setInitialState("idle")
      .addTransition("idle", "ev.start", "working")
      .addTransition("working", "ev.charge", "charging")
      .addTransition("charging", "ev.done", "idle")
      .onDone("working", "idle")
      .addGlobalTransition("ev.estop", "estop")
      .addTransition("estop", "ev.reset", "idle");

  return builder.build();
}

}  // 结束匿名命名空间

// 构造独立运行节点并按 ROS 参数初始化桥接器
SmNode::SmNode(const rclcpp::NodeOptions& node_options,
               std::shared_ptr<easy_sm::core::StateMachine> custom_state_machine)
    : rclcpp::Node("easy_sm_node", node_options) {
  // 声明节点可配置参数
  const std::string machine_name =
      this->declare_parameter<std::string>("machine_name", "easy_sm_node");
  // 状态机调度频率参数
  const double tick_rate_hz =
      this->declare_parameter<double>("tick_rate_hz", 20.0);
  // 状态快照发布频率参数
  const double status_publish_rate_hz =
      this->declare_parameter<double>("status_publish_rate_hz", 5.0);
  // ROS 接口命名前缀参数
  const std::string namespace_prefix =
      this->declare_parameter<std::string>("namespace_prefix", "~/");
  // 最大事件队列深度参数
  const std::int64_t queue_size_param =
      this->declare_parameter<std::int64_t>("max_event_queue_size", 256);
  // 是否自动启动状态机参数
  const bool autostart = this->declare_parameter<bool>("autostart", true);

  // 规范化队列深度，确保至少为 1
  const std::size_t max_queue_size =
      (queue_size_param > 0) ? static_cast<std::size_t>(queue_size_param) : 1u;

  // 提取当前节点的九大核心接口集合
  const RosNodeInterfaces interfaces = extractInterfacesFromThis(this);

  if (custom_state_machine != nullptr) {
    state_machine_ = std::move(custom_state_machine);
  } else {
    state_machine_ = buildDefaultDemoStateMachine(interfaces, machine_name,
                                                  max_queue_size);
  }

  // 组装桥接器运行选项
  BridgeOptions bridge_opts;
  bridge_opts.tick_rate_hz = tick_rate_hz;
  bridge_opts.status_publish_rate_hz = status_publish_rate_hz;
  bridge_opts.namespace_prefix = namespace_prefix;

  bridge_.reset(new RosStateMachineBridge(interfaces, state_machine_,
                                          std::move(bridge_opts)));
  if (autostart) {
    (void)bridge_->start();
  }
}

// 析构函数，自动安全停止状态机与桥接器
SmNode::~SmNode() { shutdown(); }

// 获取内部 ROS 2 状态机桥接器引用
RosStateMachineBridge& SmNode::bridge() noexcept { return *bridge_; }

// 获取受控核心状态机共享指针
std::shared_ptr<easy_sm::core::StateMachine> SmNode::stateMachine()
    const noexcept {
  return state_machine_;
}

// 安全停止状态机与桥接器
void SmNode::shutdown() {
  if (bridge_) {
    (void)bridge_->stop();
  }
}

}  // 结束 ros 命名空间
}  // 结束 easy_sm 命名空间
