#include <memory>
#include <string>
#include <vector>

#include "easy_sm_examples/nav2_stub_server.hpp"
#include "easy_sm_examples/patrol_machine.hpp"
#include "easy_sm_ros/ros_bridge.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/rclcpp.hpp"

// 巡检示例实时 ROS 2 演示节点入口（支持内置/外部 Nav2 服务端与 --self-check 模式）
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  // 解析剔除 ROS 参数后的用户 CLI 参数列表
  const std::vector<std::string> non_ros_args =
      rclcpp::remove_ros_arguments(argc, argv);
  // 是否通过命令行请求执行有限自检模式
  bool cli_self_check = false;
  for (const std::string& arg : non_ros_args) {
    if (arg == "--self-check") {
      cli_self_check = true;
      break;
    }
  }

  if (cli_self_check) {
    rclcpp::shutdown();
    return easy_sm::examples::runPatrolSelfCheck(argc, argv);
  }

  // 创建巡检演示主节点并声明运行参数
  auto node = std::make_shared<rclcpp::Node>("patrol_demo_node");
  // 是否启用同进程内置 Nav2 桩服务端
  const bool use_nav2_stub =
      node->declare_parameter<bool>("use_nav2_stub", true);
  // 对接的 Nav2 NavigateToPose 动作名称
  const std::string nav2_action_name =
      node->declare_parameter<std::string>("nav2_action_name",
                                           "navigate_to_pose");
  // 是否通过 ROS 参数触发有限自检模式
  const bool param_self_check =
      node->declare_parameter<bool>("self_check", false);
  // 启动后是否自动触发开始巡检事件
  const bool auto_start_patrol =
      node->declare_parameter<bool>("auto_start_patrol", true);
  // 状态机周期调度频率（Hz）
  const double tick_rate_hz =
      node->declare_parameter<double>("tick_rate_hz", 20.0);

  if (param_self_check) {
    node.reset();
    rclcpp::shutdown();
    return easy_sm::examples::runPatrolSelfCheck(argc, argv);
  }

  // 配置并构建巡检分层状态机
  easy_sm::examples::PatrolMachineConfig cfg;
  cfg.machine_name = "patrol_demo";
  cfg.nav2_action_name = nav2_action_name;

  // 巡检状态机共享指针
  std::shared_ptr<easy_sm::core::StateMachine> sm =
      easy_sm::examples::buildPatrolStateMachine(
          easy_sm::ros::RosNodeInterfaces(node), cfg);
  if (!sm) {
    RCLCPP_ERROR(node->get_logger(), "Failed to build patrol state machine");
    node.reset();
    rclcpp::shutdown();
    return 1;
  }

  // 可选同进程本地 Nav2 桩服务端实例
  std::unique_ptr<easy_sm::examples::Nav2StubServer> nav_stub;
  if (use_nav2_stub) {
    nav_stub = std::make_unique<easy_sm::examples::Nav2StubServer>(
        node, nav2_action_name);
    nav_stub->step_delay_ms.store(200);
    nav_stub->total_steps.store(5);
  }

  // 配置并挂载 RosStateMachineBridge
  easy_sm::ros::BridgeOptions bridge_opts;
  bridge_opts.tick_rate_hz = tick_rate_hz;
  bridge_opts.status_publish_rate_hz = 2.0;
  bridge_opts.use_separate_callback_groups = true;
  auto bridge = std::make_unique<easy_sm::ros::RosStateMachineBridge>(
      node, sm, bridge_opts);
  if (bridge->start() != easy_sm::core::ErrorCode::Ok) {
    RCLCPP_ERROR(node->get_logger(), "Failed to start RosStateMachineBridge");
    if (nav_stub) {
      nav_stub->stop();
      nav_stub.reset();
    }
    bridge.reset();
    sm.reset();
    node.reset();
    rclcpp::shutdown();
    return 1;
  }

  if (auto_start_patrol) {
    (void)sm->postEvent("ev.start_patrol");
  }

  RCLCPP_INFO(
      node->get_logger(),
      "patrol_demo_node running (use_nav2_stub=%s, nav2_action_name='%s')",
      use_nav2_stub ? "true" : "false", nav2_action_name.c_str());

  // 使用多线程执行器并发处理定时 tick、服务、Bridge 与 Nav2 回调
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  // 收到 SIGINT 后先停止桩服务端再停止桥接器与节点
  if (nav_stub) {
    nav_stub->stop();
    nav_stub.reset();
  }
  (void)bridge->stop();
  executor.remove_node(node);
  bridge.reset();
  sm.reset();
  node.reset();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
