#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "easy_sm/core/state.hpp"
#include "easy_sm/core/state_context.hpp"
#include "easy_sm/core/types.hpp"
#include "easy_sm_ros/ros_action_state.hpp"
#include "easy_sm_ros/ros_node_interfaces.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/callback_group.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace easy_sm {
namespace examples {

// 巡检航点数据结构，描述二维目标位姿与可读标签
struct PatrolWaypoint {
  // 目标位置 X 坐标（米）
  double x{0.0};

  // 目标位置 Y 坐标（米）
  double y{0.0};

  // 目标朝向偏航角（弧度）
  double yaw{0.0};

  // 航点可读名称标签
  std::string label;
};

// 对接 Nav2 NavigateToPose 动作的巡检导航状态，支持执行世代隔离与遥测上报
class NavigateToPoseState
    : public easy_sm::ros::RosActionState<nav2_msgs::action::NavigateToPose> {
 public:
  // 父类异步动作状态类型别名
  using BaseState =
      easy_sm::ros::RosActionState<nav2_msgs::action::NavigateToPose>;

  // NavigateToPose 动作消息类型别名
  using NavigateToPose = nav2_msgs::action::NavigateToPose;

  // 返回示例默认的三角巡检航点列表
  static std::vector<PatrolWaypoint> defaultWaypoints() {
    return {
        PatrolWaypoint{2.0, 0.0, 0.0, "wp_alpha"},
        PatrolWaypoint{2.0, 2.0, 1.57, "wp_beta"},
        PatrolWaypoint{0.0, 2.0, 3.14, "wp_gamma"},
    };
  }

  // 基于统一节点接口集合构造 NavigateToPose 导航状态（默认创建 Reentrant 回调组）
  NavigateToPoseState(
      easy_sm::core::StateId id,
      easy_sm::ros::RosNodeInterfaces interfaces,
      std::string action_name = "navigate_to_pose",  // Nav2 动作名称
      std::vector<PatrolWaypoint> waypoints = defaultWaypoints(),
      rclcpp::CallbackGroup::SharedPtr callback_group = nullptr)
      : BaseState(std::move(id),
                  std::move(interfaces),
                  std::move(action_name),
                  resolveCallbackGroup(interfaces, std::move(callback_group))),
        waypoints_(waypoints.empty() ? defaultWaypoints()
                                     : std::move(waypoints)) {}

  // 基于普通 rclcpp::Node 共享指针构造 NavigateToPose 导航状态
  NavigateToPoseState(
      easy_sm::core::StateId id,
      const rclcpp::Node::SharedPtr& node,
      std::string action_name = "navigate_to_pose",  // Nav2 动作名称
      std::vector<PatrolWaypoint> waypoints = defaultWaypoints(),
      rclcpp::CallbackGroup::SharedPtr callback_group = nullptr)
      : NavigateToPoseState(std::move(id),
                            easy_sm::ros::RosNodeInterfaces(node),
                            std::move(action_name),
                            std::move(waypoints),
                            std::move(callback_group)) {}

  // 获取已发送导航目标总次数
  int goalCount() const noexcept { return goal_count_.load(); }

  // 获取已收到导航反馈总次数
  int feedbackCount() const noexcept { return feedback_count_.load(); }

  // 获取已收到导航结果总次数
  int resultCount() const noexcept { return result_count_.load(); }

  // 获取服务端未就绪触发次数
  int unavailableCount() const noexcept { return unavailable_count_.load(); }

  // 获取目标被服务端拒绝次数
  int rejectedCount() const noexcept { return rejected_count_.load(); }

  // 获取最近一次反馈的剩余距离（米）
  double lastDistanceRemaining() const noexcept {
    return last_distance_remaining_.load();
  }

  // 获取配置的巡检航点总数
  int waypointCount() const noexcept {
    return static_cast<int>(waypoints_.size());
  }

 protected:
  // 根据根黑板中的 waypoint_idx 构造 NavigateToPose 目标请求
  Goal buildGoal(easy_sm::core::StateContext& ctx) override {
    // 巡检航点总数量
    const int count = static_cast<int>(waypoints_.size());
    // 从根黑板读取当前航点索引并取模归一化
    int raw_idx = ctx.blackboard().getOr<int>("waypoint_idx", 0);
    if (raw_idx < 0) {
      raw_idx = 0;
    }
    // 归一化后的有效航点下标
    const std::size_t idx = static_cast<std::size_t>(raw_idx % count);
    const PatrolWaypoint& wp = waypoints_[idx];

    ctx.blackboard().setGlobal<int>("waypoint_count", count);
    ctx.blackboard().setGlobal<int>("waypoint_idx", static_cast<int>(idx));
    ctx.blackboard().setGlobal<std::string>("active_waypoint_label", wp.label);
    ctx.blackboard().setGlobal<std::string>("last_nav_status", "sending");

    // 待填充的 NavigateToPose 目标消息
    Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = rosClock()->now();
    goal.pose.pose.position.x = wp.x;
    goal.pose.pose.position.y = wp.y;
    goal.pose.pose.position.z = 0.0;
    goal.pose.pose.orientation.x = 0.0;
    goal.pose.pose.orientation.y = 0.0;
    goal.pose.pose.orientation.z = std::sin(wp.yaw * 0.5);
    goal.pose.pose.orientation.w = std::cos(wp.yaw * 0.5);
    goal.behavior_tree = "";

    goal_count_.fetch_add(1);
    return goal;
  }

  // 收到 Nav2 周期反馈时更新黑板剩余距离遥测
  void onFeedback(easy_sm::core::StateContext& ctx,
                  const std::shared_ptr<const Feedback>& feedback) override {
    feedback_count_.fetch_add(1);
    // 当前导航剩余距离（米）
    const double remaining = static_cast<double>(feedback->distance_remaining);
    last_distance_remaining_.store(remaining);
    ctx.blackboard().setGlobal<double>("distance_remaining", remaining);
  }

  // 收到 Nav2 最终结果时校验状态码并按当前执行世代投递成功或失败事件
  void onResult(easy_sm::core::StateContext& ctx,
                const WrappedResult& result) override {
    result_count_.fetch_add(1);

    // 校验动作状态码与 Jazzy NavigateToPose 结果错误码是否均为成功
    const bool nav_ok =
        (result.code == rclcpp_action::ResultCode::SUCCEEDED) &&
        (!result.result ||
         result.result->error_code == NavigateToPose::Result::NONE);

    if (nav_ok) {
      last_distance_remaining_.store(0.0);
      ctx.blackboard().setGlobal<double>("distance_remaining", 0.0);
      ctx.blackboard().setGlobal<int>("recovery_attempts", 0);
      ctx.blackboard().setGlobal<std::string>("last_nav_status", "succeeded");
      (void)ctx.postEventIfCurrent(
          ctx.epoch(), easy_sm::core::builtin::kEventStateSucceeded);
      return;
    }

    if (result.code == rclcpp_action::ResultCode::CANCELED) {
      ctx.blackboard().setGlobal<std::string>("last_nav_status", "canceled");
    } else {
      ctx.blackboard().setGlobal<std::string>("last_nav_status", "aborted");
    }
    (void)ctx.postEventIfCurrent(
        ctx.epoch(), easy_sm::core::builtin::kEventStateFailed);
  }

  // 当 NavigateToPose 服务端未就绪时记录遥测并交由基类按世代投递失败事件
  void onServerUnavailable(easy_sm::core::StateContext& ctx) override {
    unavailable_count_.fetch_add(1);
    ctx.blackboard().setGlobal<std::string>("last_nav_status",
                                            "server_unavailable");
    BaseState::onServerUnavailable(ctx);
  }

  // 当目标被 NavigateToPose 服务端拒绝时记录遥测并交由基类按世代投递失败事件
  void onGoalRejected(easy_sm::core::StateContext& ctx) override {
    rejected_count_.fetch_add(1);
    ctx.blackboard().setGlobal<std::string>("last_nav_status", "rejected");
    BaseState::onGoalRejected(ctx);
  }

 private:
  // 确保客户端回调组非空，默认创建独立的 Reentrant 回调组
  static rclcpp::CallbackGroup::SharedPtr resolveCallbackGroup(
      const easy_sm::ros::RosNodeInterfaces& interfaces,
      rclcpp::CallbackGroup::SharedPtr callback_group) {
    if (callback_group) {
      return callback_group;
    }
    return interfaces.node_base->create_callback_group(
        rclcpp::CallbackGroupType::Reentrant);
  }

  // 巡检航点列表
  std::vector<PatrolWaypoint> waypoints_;

  // 已发送导航目标次数计数器
  std::atomic<int> goal_count_{0};

  // 已收到反馈消息次数计数器
  std::atomic<int> feedback_count_{0};

  // 已收到结果回调次数计数器
  std::atomic<int> result_count_{0};

  // 服务端未就绪次数计数器
  std::atomic<int> unavailable_count_{0};

  // 目标被服务端拒绝次数计数器
  std::atomic<int> rejected_count_{0};

  // 最近一次反馈的剩余距离缓存值
  std::atomic<double> last_distance_remaining_{0.0};
};

// 到达航点后的驻留巡检状态，完成检查后推进航点索引并累计圈数
class PatrolInspectState : public easy_sm::core::StateBase {
 public:
  // 构造巡检采样状态，指定所需驻留 tick 次数与总航点数
  explicit PatrolInspectState(easy_sm::core::StateId id,
                              int inspect_ticks = 3,
                              int waypoint_count = 3)  // 巡检航点总数
      : easy_sm::core::StateBase(std::move(id)),
        inspect_ticks_(std::max(1, inspect_ticks)),
        waypoint_count_(std::max(1, waypoint_count)) {}

  // 进入巡检状态时重置本次停留计数并刷新巡检计数
  void onEnter(easy_sm::core::StateContext& ctx) override {
    ticks_in_visit_ = 0;
    inspect_enter_count_.fetch_add(1);
    ctx.blackboard().setGlobal<std::string>("last_nav_status", "inspecting");
  }

  // 周期推进巡检进度，达到指定 tick 数后切换下一航点并返回成功
  easy_sm::core::UpdateResult onUpdate(easy_sm::core::StateContext& ctx,
                                       easy_sm::core::Duration) override {
    if (hold_inspect_.load()) {
      return easy_sm::core::UpdateResult::Running;
    }
    ++ticks_in_visit_;
    if (ticks_in_visit_ < inspect_ticks_) {
      return easy_sm::core::UpdateResult::Running;
    }

    // 读取并推进当前航点索引，越界回绕时增加巡检圈数
    const int cur_idx = ctx.blackboard().getOr<int>("waypoint_idx", 0);
    // 下一目标航点索引
    const int next_idx = (cur_idx + 1) % waypoint_count_;
    ctx.blackboard().setGlobal<int>("waypoint_idx", next_idx);
    if (next_idx == 0) {
      // 累计已完成巡检圈数
      const int laps = ctx.blackboard().getOr<int>("patrol_laps", 0) + 1;
      ctx.blackboard().setGlobal<int>("patrol_laps", laps);
    }
    completed_inspections_.fetch_add(1);
    return easy_sm::core::UpdateResult::Succeeded;
  }

  // 设置或解除确定性巡检驻留开关（便于测试精确捕获 inspecting 叶子状态）
  void setHoldInspect(bool hold) noexcept { hold_inspect_.store(hold); }

  // 获取进入巡检状态总次数
  int enterCount() const noexcept { return inspect_enter_count_.load(); }

  // 获取已完成巡检总次数
  int completedCount() const noexcept { return completed_inspections_.load(); }

 private:
  // 每次巡检停留所需的周期 tick 次数
  int inspect_ticks_{3};

  // 巡检航点总数（用于索引取模回绕）
  int waypoint_count_{3};

  // 当前次进入巡检状态已执行的 tick 计数
  int ticks_in_visit_{0};

  // 确定性暂停自动完成巡检的测试控制开关
  std::atomic<bool> hold_inspect_{false};

  // 累计进入巡检状态的次数
  std::atomic<int> inspect_enter_count_{0};

  // 累计完成巡检的次数
  std::atomic<int> completed_inspections_{0};
};

// 导航失败后的故障恢复状态，在最大重试次数内自动重试，耗尽后回退空闲态
class PatrolRecoveryState : public easy_sm::core::StateBase {
 public:
  // 构造故障恢复状态，指定最大允许重试次数与恢复停留 tick 次数
  explicit PatrolRecoveryState(easy_sm::core::StateId id,
                               int max_retries = 2,
                               int recovery_ticks = 1)  // 恢复停留 tick 数
      : easy_sm::core::StateBase(std::move(id)),
        max_retries_(std::max(0, max_retries)),
        recovery_ticks_(std::max(1, recovery_ticks)) {}

  // 进入恢复状态时递增连续恢复尝试计数
  void onEnter(easy_sm::core::StateContext& ctx) override {
    ticks_in_recovery_ = 0;
    // 更新后的连续恢复尝试次数
    const int attempts =
        ctx.blackboard().getOr<int>("recovery_attempts", 0) + 1;
    ctx.blackboard().setGlobal<int>("recovery_attempts", attempts);
    recovery_enter_count_.fetch_add(1);
  }

  // 周期执行恢复步骤，未超出重试上限则返回成功重试，否则返回失败退出任务
  easy_sm::core::UpdateResult onUpdate(easy_sm::core::StateContext& ctx,
                                       easy_sm::core::Duration) override {
    ++ticks_in_recovery_;
    if (ticks_in_recovery_ < recovery_ticks_) {
      return easy_sm::core::UpdateResult::Running;
    }

    // 当前累计的连续恢复次数
    const int attempts = ctx.blackboard().getOr<int>("recovery_attempts", 1);
    if (attempts <= max_retries_) {
      return easy_sm::core::UpdateResult::Succeeded;
    }
    return easy_sm::core::UpdateResult::Failed;
  }

  // 获取累计进入恢复状态次数
  int enterCount() const noexcept { return recovery_enter_count_.load(); }

 private:
  // 允许的最大连续恢复重试次数
  int max_retries_{2};

  // 每次恢复所需停留的 tick 次数
  int recovery_ticks_{1};

  // 当前次恢复中已经过的 tick 次数
  int ticks_in_recovery_{0};

  // 累计进入恢复状态的次数
  std::atomic<int> recovery_enter_count_{0};
};

// 低电量停靠充电状态，进入后逐步恢复电量直至收到充电完成事件
class ChargingState : public easy_sm::core::StateBase {
 public:
  // 构造充电状态节点
  explicit ChargingState(easy_sm::core::StateId id)
      : easy_sm::core::StateBase(std::move(id)) {}

  // 进入充电状态时记录充电标记并初始化低电量读数
  void onEnter(easy_sm::core::StateContext& ctx) override {
    charge_enter_count_.fetch_add(1);
    // 进入充电前的电量百分比
    const double current_pct = ctx.blackboard().getOr<double>("battery_pct", 20.0);
    ctx.blackboard().setGlobal<double>("battery_pct", current_pct);
    ctx.blackboard().setGlobal<bool>("is_charging", true);
  }

  // 周期模拟充电回血过程并保持在充电状态等待 ev.charged 事件
  easy_sm::core::UpdateResult onUpdate(easy_sm::core::StateContext& ctx,
                                       easy_sm::core::Duration) override {
    // 逐步提升当前电量百分比（上限 100）
    const double next_pct =
        std::min(100.0, ctx.blackboard().getOr<double>("battery_pct", 20.0) + 5.0);
    ctx.blackboard().setGlobal<double>("battery_pct", next_pct);
    return easy_sm::core::UpdateResult::Running;
  }

  // 退出充电状态时仅在收到充满事件下更新满电遥测，始终清除充电中标记
  void onExit(easy_sm::core::StateContext& ctx) override {
    if (ctx.triggerEvent() != nullptr &&
        ctx.triggerEvent()->id == "ev.charged") {
      ctx.blackboard().setGlobal<double>("battery_pct", 100.0);
    }
    ctx.blackboard().setGlobal<bool>("is_charging", false);
  }

  // 获取累计进入充电状态次数
  int enterCount() const noexcept { return charge_enter_count_.load(); }

 private:
  // 累计进入充电状态的次数
  std::atomic<int> charge_enter_count_{0};
};

}  // 结束 examples 命名空间
}  // 结束 easy_sm 命名空间
