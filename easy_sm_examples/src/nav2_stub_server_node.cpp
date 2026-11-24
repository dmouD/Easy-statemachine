#include <memory>
#include <string>

#include "easy_sm_examples/nav2_stub_server.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/rclcpp.hpp"

// 独立 Nav2 NavigateToPose 桩服务端节点入口，供多进程 Launch 演示使用
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  // 创建独立桩服务端节点并声明参数
  auto node = std::make_shared<rclcpp::Node>("nav2_stub_server_node");
  // 对外暴露的 NavigateToPose 动作名称
  const std::string action_name =
      node->declare_parameter<std::string>("action_name", "navigate_to_pose");
  // 每步反馈延迟毫秒数
  const int step_delay_ms =
      static_cast<int>(node->declare_parameter<int>("step_delay_ms", 250));
  // 模拟单次导航的总反馈步数
  const int total_steps =
      static_cast<int>(node->declare_parameter<int>("total_steps", 5));

  // 创建线程安全的 Nav2 桩服务端
  auto stub_server =
      std::make_unique<easy_sm::examples::Nav2StubServer>(node, action_name);
  stub_server->step_delay_ms.store(step_delay_ms);
  stub_server->total_steps.store(total_steps);

  RCLCPP_INFO(node->get_logger(),
              "nav2_stub_server_node serving '%s' (step_delay_ms=%d, steps=%d)",
              action_name.c_str(), step_delay_ms, total_steps);

  // 使用多线程执行器运行服务端并等待退出信号
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  stub_server->stop();
  stub_server.reset();
  executor.remove_node(node);
  node.reset();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
