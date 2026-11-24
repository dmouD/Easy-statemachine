#pragma once

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "easy_sm/core/state_machine.hpp"
#include "easy_sm/core/types.hpp"
#include "easy_sm_examples/patrol_states.hpp"
#include "easy_sm_ros/ros_node_interfaces.hpp"

namespace easy_sm {
namespace examples {

// 巡检示例状态机装配配置结构体
struct PatrolMachineConfig {
  // 状态机实例名称
  std::string machine_name{"patrol_demo"};

  // 对接 Nav2 NavigateToPose 的相对或绝对动作名称
  std::string nav2_action_name{"navigate_to_pose"};

  // 到达航点后的巡检停留 tick 次数
  int inspect_ticks{3};

  // 故障恢复状态的停留 tick 次数
  int recovery_ticks{1};

  // 连续导航失败允许的最大重试次数
  int max_recovery_retries{2};

  // 导航状态驻留超时时长
  easy_sm::core::Duration nav_timeout{std::chrono::seconds(30)};

  // 导航状态协作式抢占取消宽限时长
  easy_sm::core::Duration nav_preempt_timeout{std::chrono::seconds(3)};

  // 巡检航点列表（默认使用三角巡检航点）
  std::vector<PatrolWaypoint> waypoints{NavigateToPoseState::defaultWaypoints()};
};

// 巡检状态机内部关键叶子状态句柄集合（便于自检与集成测试观测状态行为）
struct PatrolMachineHandles {
  // Nav2 导航动作状态句柄
  std::shared_ptr<NavigateToPoseState> move_state;

  // 航点驻留巡检状态句柄
  std::shared_ptr<PatrolInspectState> inspect_state;

  // 导航故障恢复状态句柄
  std::shared_ptr<PatrolRecoveryState> recovery_state;

  // 低电量充电状态句柄
  std::shared_ptr<ChargingState> charging_state;
};

// 构建 3 层分层巡检-充电(Deep History)-恢复-急停抢占状态机实例
std::unique_ptr<easy_sm::core::StateMachine> buildPatrolStateMachine(
    const easy_sm::ros::RosNodeInterfaces& interfaces,
    const PatrolMachineConfig& cfg = PatrolMachineConfig(),
    PatrolMachineHandles* out_handles = nullptr);

// 运行非交互式全链路自检流程（覆盖 Nav2 反馈、Deep History、Abort 恢复、缺失服务端与 Critical 急停），成功返回 0
int runPatrolSelfCheck(int argc, char** argv);

}  // 结束 examples 命名空间
}  // 结束 easy_sm 命名空间
