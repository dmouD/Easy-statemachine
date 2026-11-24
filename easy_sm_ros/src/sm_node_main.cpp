#include <memory>

#include "easy_sm_ros/sm_node.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"

// 独立状态机 ROS 2 节点可执行程序主入口函数
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  // 创建独立运行状态机节点实例
  std::shared_ptr<easy_sm::ros::SmNode> node =
      std::make_shared<easy_sm::ros::SmNode>();

  // 创建多线程执行器以隔离定时器、服务与动作回调组并发执行
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  node->shutdown();
  executor.remove_node(node);
  node.reset();

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
