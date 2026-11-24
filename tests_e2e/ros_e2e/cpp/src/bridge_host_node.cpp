#include <memory>
#include <string>

#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm_ros/ros_bridge.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace {

// 创建用于外部 ROS 2 CLI 与 Python 联调的标准多任务状态机
std::unique_ptr<easy_sm::core::StateMachine> buildBridgeHostStateMachine() {
  // 状态机构建器实例
  easy_sm::core::StateMachineBuilder builder;
  builder.addLambdaState("idle", [](easy_sm::core::LambdaState&) {})
      .addCompositeState("patrol", "patrol/a",
                         easy_sm::core::HistoryMode::Deep)
      .addLambdaState("patrol/a", [](easy_sm::core::LambdaState&) {}, "patrol")
      .addLambdaState("patrol/b", [](easy_sm::core::LambdaState&) {}, "patrol")
      .addLambdaState("estop", [](easy_sm::core::LambdaState&) {})
      .setInitialState("idle")
      .addTransition("idle", "ev.start", "patrol")
      .addTransition("patrol/a", "ev.next", "patrol/b")
      .addGlobalTransition("ev.estop", "estop")
      .addTransition("estop", "ev.reset", "idle");
  return builder.build();
}

}  // 结束匿名命名空间

// 宿主节点主入口函数，支持普通 Node 与 LifecycleNode 两种挂载模式
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  // 是否启用生命周期节点模式标志
  bool use_lifecycle = false;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--lifecycle") {
      use_lifecycle = true;
    }
  }

  // 多线程执行器实例
  rclcpp::executors::MultiThreadedExecutor executor;

  if (use_lifecycle) {
    // 生命周期节点实例
    rclcpp_lifecycle::LifecycleNode::SharedPtr lc_node =
        std::make_shared<rclcpp_lifecycle::LifecycleNode>(
            "ros_e2e_bridge_host");
    // 桥接器实例
    easy_sm::ros::RosStateMachineBridge bridge(lc_node,
                                               buildBridgeHostStateMachine());
    executor.add_node(lc_node->get_node_base_interface());
    executor.spin();
  } else {
    // 标准 ROS 2 节点实例
    rclcpp::Node::SharedPtr node =
        std::make_shared<rclcpp::Node>("ros_e2e_bridge_host");
    // 桥接器实例
    easy_sm::ros::RosStateMachineBridge bridge(node,
                                               buildBridgeHostStateMachine());
    bridge.start();
    executor.add_node(node);
    executor.spin();
    bridge.stop();
  }

  rclcpp::shutdown();
  return 0;
}
