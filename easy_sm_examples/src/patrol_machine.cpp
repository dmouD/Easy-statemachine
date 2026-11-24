#include "easy_sm_examples/patrol_machine.hpp"

#include <atomic>
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/state.hpp"
#include "easy_sm/core/visualizer.hpp"
#include "easy_sm_examples/nav2_stub_server.hpp"
#include "easy_sm_msgs/srv/get_status.hpp"
#include "easy_sm_msgs/srv/list_states.hpp"
#include "easy_sm_ros/ros_bridge.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/rclcpp.hpp"

namespace easy_sm {
namespace examples {

namespace {

// 自检运行器内部使用的多线程执行器 RAII 守护类
class SelfCheckExecGuard {
 public:
  // 默认构造函数
  SelfCheckExecGuard() = default;

  // 禁用拷贝构造函数
  SelfCheckExecGuard(const SelfCheckExecGuard&) = delete;

  // 禁用拷贝赋值运算符
  SelfCheckExecGuard& operator=(const SelfCheckExecGuard&) = delete;

  // 析构时自动停止并汇合后台自旋线程
  ~SelfCheckExecGuard() { stop(); }

  // 向执行器添加 ROS 2 节点
  void addNode(const rclcpp::Node::SharedPtr& node) { exec_.add_node(node); }

  // 启动后台线程运行 MultiThreadedExecutor::spin()
  void start() {
    if (started_.exchange(true)) {
      return;
    }
    spin_thread_ = std::thread([this]() { exec_.spin(); });
    // 等待执行器进入自旋状态的超时截止时间
    const std::chrono::steady_clock::time_point deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
    while (!exec_.is_spinning() &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }

  // 取消执行器并汇合后台线程
  void stop() {
    if (!started_.exchange(false)) {
      return;
    }
    exec_.cancel();
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
  }

 private:
  // 多线程执行器实例
  rclcpp::executors::MultiThreadedExecutor exec_;

  // 标记自旋线程是否已启动
  std::atomic<bool> started_{false};

  // 运行执行器自旋的后台线程
  std::thread spin_thread_;
};

// 在有限超时内轮询等待谓词条件成立
template <
    // 布尔谓词类型
    typename PredicateFn>
bool waitUntil(PredicateFn pred,
               std::chrono::milliseconds timeout = std::chrono::milliseconds(5000)) {
  // 计算等待截止时间点
  const std::chrono::steady_clock::time_point deadline =
      std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return pred();
}

}  // 结束匿名命名空间

// 构建 3 层分层巡检-充电(Deep History)-恢复-急停抢占状态机实例
std::unique_ptr<easy_sm::core::StateMachine> buildPatrolStateMachine(
    const easy_sm::ros::RosNodeInterfaces& interfaces,
    const PatrolMachineConfig& cfg,
    PatrolMachineHandles* out_handles) {
  // 注入 ROS 时钟与日志器的核心状态机配置选项
  easy_sm::core::StateMachineOptions opts =
      easy_sm::ros::RosStateMachineBridge::makeStateMachineOptions(
          interfaces, cfg.machine_name);

  // 状态机流式装配器
  easy_sm::core::StateMachineBuilder builder(opts);

  // 创建巡检航点总数（至少为 1）
  const int wp_count =
      cfg.waypoints.empty()
          ? static_cast<int>(NavigateToPoseState::defaultWaypoints().size())
          : static_cast<int>(cfg.waypoints.size());

  // 构造各核心功能状态共享指针
  auto move_state = std::make_shared<NavigateToPoseState>(
      "operational/patrol/moving", interfaces, cfg.nav2_action_name,
      cfg.waypoints);
  auto inspect_state = std::make_shared<PatrolInspectState>(
      "operational/patrol/inspecting", cfg.inspect_ticks, wp_count);
  auto recovery_state = std::make_shared<PatrolRecoveryState>(
      "operational/recovery", cfg.max_recovery_retries, cfg.recovery_ticks);
  auto charging_state = std::make_shared<ChargingState>("charging");

  // 构建 3 层 HSM 状态树与完整转移规则
  builder
      .addLambdaState(
          "idle",
          [wp_count](easy_sm::core::LambdaState& st) {
            st.onEnter([wp_count](easy_sm::core::StateContext& ctx) {
              if (!ctx.blackboard().has("waypoint_idx")) {
                ctx.blackboard().setGlobal<int>("waypoint_idx", 0);
              }
              ctx.blackboard().setGlobal<int>("waypoint_count", wp_count);
              if (!ctx.blackboard().has("patrol_laps")) {
                ctx.blackboard().setGlobal<int>("patrol_laps", 0);
              }
              if (!ctx.blackboard().has("battery_pct")) {
                ctx.blackboard().setGlobal<double>("battery_pct", 100.0);
              }
              if (!ctx.blackboard().has("recovery_attempts")) {
                ctx.blackboard().setGlobal<int>("recovery_attempts", 0);
              }
            });
          })
      .addCompositeState("operational", "operational/patrol",
                         easy_sm::core::HistoryMode::Deep)
      .addCompositeState("operational/patrol", "operational/patrol/moving",
                         easy_sm::core::HistoryMode::Deep, "operational")
      .addState(move_state, "operational/patrol",
                easy_sm::core::StateConfig(cfg.nav_timeout,
                                           cfg.nav_preempt_timeout, true))
      .addState(inspect_state, "operational/patrol")
      .addState(recovery_state, "operational")
      .addState(charging_state)
      .addLambdaState(
          "estop",
          [](easy_sm::core::LambdaState& st) {
            st.onEnter([](easy_sm::core::StateContext& ctx) {
              ctx.blackboard().setGlobal<bool>("estop_active", true);
              ctx.blackboard().setGlobal<std::string>("last_nav_status",
                                                      "estop");
              ctx.logger().warn("Entered emergency stop state");
            });
            st.onExit([](easy_sm::core::StateContext& ctx) {
              ctx.blackboard().setGlobal<bool>("estop_active", false);
            });
          })
      .setInitialState("idle")
      .addTransition(
          "idle", "ev.start_patrol", "operational/patrol/moving", nullptr,
          [](easy_sm::core::StateContext& ctx, const easy_sm::core::Event&) {
            ctx.blackboard().setGlobal<int>("recovery_attempts", 0);
          })
      .onDone("operational/patrol/moving", "operational/patrol/inspecting")
      .onFail("operational/patrol/moving", "operational/recovery")
      .onTimeout("operational/patrol/moving", "operational/recovery")
      .onDone("operational/patrol/inspecting", "operational/patrol/moving")
      .onDone("operational/recovery", "operational/patrol/moving")
      .onFail("operational/recovery", "idle")
      .addTransition("operational", "ev.low_battery", "charging")
      .addTransition("charging", "ev.charged", "operational")
      .addGlobalTransition(
          "ev.estop", "estop", nullptr,
          [](easy_sm::core::StateContext& ctx, const easy_sm::core::Event&) {
            ctx.blackboard().setGlobal<std::string>("estop_reason",
                                                    "critical_estop");
          },
          100)
      .addTransition("estop", "ev.reset", "idle");

  // 校验并在失败时输出诊断日志
  std::string err_msg;
  if (builder.validate(&err_msg) != easy_sm::core::ErrorCode::Ok) {
    RCLCPP_ERROR(interfaces.node_logging->get_logger(),
                 "Patrol state machine validation failed: %s", err_msg.c_str());
    return nullptr;
  }

  if (out_handles != nullptr) {
    out_handles->move_state = move_state;
    out_handles->inspect_state = inspect_state;
    out_handles->recovery_state = recovery_state;
    out_handles->charging_state = charging_state;
  }

  return builder.build();
}

// 运行非交互式全链路自检流程，覆盖全部核心特性后返回退出码
int runPatrolSelfCheck(int argc, char** argv) {
  // 标记本函数是否负责初始化和关闭 rclcpp
  bool initialized_here = false;
  if (!rclcpp::ok()) {
    rclcpp::init(argc, argv);
    initialized_here = true;
  }

  // 自检最终是否通过的标志位
  bool passed = false;

  {
    // 宿主节点（挂载状态机桥接器与 NavigateToPose 客户端）
    auto host_node = std::make_shared<rclcpp::Node>("patrol_self_check_host");
    // 桩服务端节点（托管 Nav2StubServer 与服务探测客户端）
    auto stub_node =
        std::make_shared<rclcpp::Node>("patrol_self_check_nav2_stub");

    // 配置快速且确定性的自检状态机参数
    PatrolMachineConfig cfg;
    cfg.machine_name = "patrol_self_check";
    cfg.nav2_action_name = "navigate_to_pose";
    cfg.inspect_ticks = 2;
    cfg.recovery_ticks = 1;
    cfg.max_recovery_retries = 1;
    cfg.nav_timeout = std::chrono::seconds(10);
    cfg.nav_preempt_timeout = std::chrono::seconds(2);

    // 关键叶子状态观测句柄集合
    PatrolMachineHandles handles;
    // 构建并共享巡检状态机实例
    std::shared_ptr<easy_sm::core::StateMachine> sm =
        buildPatrolStateMachine(easy_sm::ros::RosNodeInterfaces(host_node), cfg,
                                &handles);
    if (!sm) {
      RCLCPP_ERROR(host_node->get_logger(),
                   "Self-check failed: buildPatrolStateMachine returned null");
      if (initialized_here && rclcpp::ok()) {
        rclcpp::shutdown();
      }
      return 1;
    }

    // 配置并启动 ROS 2 状态机桥接器
    easy_sm::ros::BridgeOptions bridge_opts;
    bridge_opts.tick_rate_hz = 40.0;
    bridge_opts.status_publish_rate_hz = 10.0;
    bridge_opts.use_separate_callback_groups = true;
    auto bridge = std::make_unique<easy_sm::ros::RosStateMachineBridge>(
        host_node, sm, bridge_opts);

    // 本地 Nav2 动作桩服务端指针（须在桥接器与执行器停止后再停止销毁）
    std::unique_ptr<Nav2StubServer> nav_stub;

    // 启动多线程执行器守护
    SelfCheckExecGuard exec_guard;
    exec_guard.addNode(host_node);
    exec_guard.addNode(stub_node);
    exec_guard.start();

    // 统一按安全顺序停止并销毁全部自检资源（先桥接器与执行器，再动作桩服务端，最后节点）
    auto teardownAll = [&]() {
      if (bridge) {
        (void)bridge->stop();
      }
      exec_guard.stop();
      if (nav_stub) {
        nav_stub->stop();
        nav_stub.reset();
      }
      bridge.reset();
      sm.reset();
      stub_node.reset();
      host_node.reset();
    };

    if (bridge->start() != easy_sm::core::ErrorCode::Ok) {
      RCLCPP_ERROR(host_node->get_logger(),
                   "Self-check failed: bridge.start() failed");
      teardownAll();
      if (initialized_here && rclcpp::ok()) {
        rclcpp::shutdown();
      }
      return 1;
    }

    // 辅助自检检查宏逻辑函数，统一记录失败步骤并安全清理资源
    auto failStep = [&](const std::string& msg) -> int {
      RCLCPP_ERROR(host_node->get_logger(), "Self-check failed: %s",
                   msg.c_str());
      teardownAll();
      if (initialized_here && rclcpp::ok()) {
        rclcpp::shutdown();
      }
      return 1;
    };

    // 阶段 1：验证缺少 Nav2 服务端时平稳触发 onFail -> operational/recovery 并重试耗尽回退 idle
    if (sm->postEvent("ev.start_patrol") != easy_sm::core::ErrorCode::Ok) {
      return failStep("postEvent(ev.start_patrol) in phase 1");
    }
    if (!waitUntil([&]() {
          return handles.move_state->unavailableCount() >= 1 &&
                 handles.recovery_state->enterCount() >= 1 &&
                 sm->currentLeafState() == "idle";
        })) {
      return failStep("phase 1 missing Nav2 server graceful onFail recovery");
    }
    RCLCPP_INFO(host_node->get_logger(),
                "[SelfCheck 1/6] Missing Nav2 server graceful onFail -> recovery -> idle OK");

    // 阶段 2：启动本地 Nav2StubServer 并验证反馈上报与 SUCCEEDED -> operational/patrol/inspecting
    nav_stub = std::make_unique<Nav2StubServer>(stub_node, "navigate_to_pose");
    nav_stub->step_delay_ms.store(20);
    nav_stub->total_steps.store(3);
    if (!handles.move_state->actionClient()->wait_for_action_server(
            std::chrono::seconds(5))) {
      return failStep("wait_for_action_server timed out");
    }

    handles.inspect_state->setHoldInspect(true);
    if (sm->postEvent("ev.start_patrol") != easy_sm::core::ErrorCode::Ok) {
      return failStep("postEvent(ev.start_patrol) in phase 2");
    }
    if (!waitUntil([&]() {
          return sm->currentLeafState() == "operational/patrol/inspecting";
        })) {
      return failStep("phase 2 transition to operational/patrol/inspecting");
    }
    if (handles.move_state->feedbackCount() < 2 ||
        nav_stub->succeeded_goals.load() < 1) {
      return failStep("phase 2 feedbackCount or succeeded_goals check");
    }
    RCLCPP_INFO(host_node->get_logger(),
                "[SelfCheck 2/6] Nav2 NavigateToPose feedback & SUCCEEDED -> inspecting OK");

    // 阶段 3：验证从 inspecting 触发 ev.low_battery -> charging -> ev.charged 经 Deep History 恢复到 inspecting
    if (sm->postEvent("ev.low_battery", easy_sm::core::EventPriority::High) !=
        easy_sm::core::ErrorCode::Ok) {
      return failStep("postEvent(ev.low_battery) in phase 3");
    }
    if (!waitUntil([&]() { return sm->currentLeafState() == "charging"; })) {
      return failStep("phase 3 transition to charging");
    }
    if (sm->postEvent("ev.charged") != easy_sm::core::ErrorCode::Ok) {
      return failStep("postEvent(ev.charged) in phase 3");
    }
    if (!waitUntil([&]() {
          return sm->currentLeafState() == "operational/patrol/inspecting";
        })) {
      return failStep("phase 3 HistoryMode::Deep restore to inspecting");
    }
    // 校验 Deep History 直接恢复到 inspecting，未重新进入 moving 发送新目标
    if (handles.move_state->goalCount() != 1 ||
        nav_stub->received_goals.load() != 1) {
      return failStep(
          "phase 3 HistoryMode::Deep unexpectedly re-entered moving");
    }
    RCLCPP_INFO(host_node->get_logger(),
                "[SelfCheck 3/6] HistoryMode::Deep resume inspecting -> charging -> inspecting OK");

    // 阶段 4：放行巡检进入 moving，验证移动中低电量优雅抢占取消 Nav2 目标并 Deep 恢复到 moving
    nav_stub->hold_until_released.store(true);
    // 记录进入本阶段前已收到的目标总数
    const int goals_before_phase4 = nav_stub->received_goals.load();
    handles.inspect_state->setHoldInspect(false);
    if (!waitUntil([&]() {
          return sm->currentLeafState() == "operational/patrol/moving" &&
                 nav_stub->received_goals.load() > goals_before_phase4;
        })) {
      return failStep("phase 4 moving state with active Nav2 goal");
    }
    if (sm->postEvent("ev.low_battery", easy_sm::core::EventPriority::High) !=
        easy_sm::core::ErrorCode::Ok) {
      return failStep("postEvent(ev.low_battery) while moving in phase 4");
    }
    if (!waitUntil([&]() {
          return sm->currentLeafState() == "charging" &&
                 nav_stub->canceled_goals.load() >= 1;
        })) {
      return failStep("phase 4 Nav2 goal cancel and charging entry");
    }
    RCLCPP_INFO(host_node->get_logger(),
                "[SelfCheck 4/6] Low-battery preempt cancels Nav2 goal -> charging OK");

    // 阶段 5：预置下次目标 ABORTED，充电恢复 moving 后触发 onFail -> recovery -> 重试成功
    nav_stub->hold_until_released.store(false);
    nav_stub->abort_next_goal.store(true);
    // 记录本阶段恢复前的成功次数与恢复进入次数
    const int succeeded_before_phase5 = nav_stub->succeeded_goals.load();
    // 记录恢复前进入 recovery 的次数
    const int recovery_before_phase5 = handles.recovery_state->enterCount();
    if (sm->postEvent("ev.charged") != easy_sm::core::ErrorCode::Ok) {
      return failStep("postEvent(ev.charged) in phase 5");
    }
    if (!waitUntil([&]() {
          return nav_stub->aborted_goals.load() >= 1 &&
                 handles.recovery_state->enterCount() > recovery_before_phase5 &&
                 nav_stub->succeeded_goals.load() > succeeded_before_phase5;
        })) {
      return failStep("phase 5 Nav2 ABORTED -> recovery -> retry succeed");
    }
    RCLCPP_INFO(host_node->get_logger(),
                "[SelfCheck 5/6] Nav2 ABORTED -> operational/recovery -> retry OK");

    // 阶段 6：验证 Critical ev.estop 立即抢占活跃 Nav2 目标、隔离过期回调并检查 Bridge 与 Mermaid 导出
    nav_stub->hold_until_released.store(true);
    nav_stub->resetReleaseGate();
    // 记录阶段 6 之前的目标总数
    const int goals_before_phase6 = nav_stub->received_goals.load();
    if (!waitUntil([&]() {
          return sm->currentLeafState() == "operational/patrol/moving" &&
                 nav_stub->received_goals.load() > goals_before_phase6;
        })) {
      return failStep("phase 6 waiting for active moving goal before estop");
    }
    nav_stub->ignore_cancel.store(true);
    nav_stub->delayed_succeed_after_cancel.store(true);
    if (sm->postEvent("ev.estop", easy_sm::core::EventPriority::Critical) !=
        easy_sm::core::ErrorCode::Ok) {
      return failStep("postEvent(ev.estop) in phase 6");
    }
    if (!waitUntil([&]() { return sm->currentLeafState() == "estop"; })) {
      return failStep("phase 6 immediate transition to estop");
    }
    nav_stub->release();
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    if (sm->currentLeafState() != "estop") {
      return failStep("phase 6 stale Nav2 callback corrupted estop state");
    }

    // 校验 Mermaid 状态图导出与 Bridge 状态查询服务可用性
    const std::string mermaid =
        sm->exportGraph(easy_sm::core::MermaidExporter());
    if (mermaid.find("operational") == std::string::npos ||
        mermaid.find("estop") == std::string::npos) {
      return failStep("phase 6 MermaidExporter missing expected states");
    }

    // 构造服务客户端校验 RosStateMachineBridge ~/list_states 与 ~/get_status
    auto list_client = stub_node->create_client<easy_sm_msgs::srv::ListStates>(
        std::string(host_node->get_fully_qualified_name()) + "/list_states");
    if (!list_client->wait_for_service(std::chrono::seconds(3))) {
      return failStep("phase 6 bridge list_states service unavailable");
    }
    auto list_req = std::make_shared<easy_sm_msgs::srv::ListStates::Request>();
    list_req->graph_format = "mermaid";
    auto list_future = list_client->async_send_request(list_req);
    if (list_future.wait_for(std::chrono::seconds(3)) !=
        std::future_status::ready) {
      return failStep("phase 6 bridge list_states call timed out");
    }
    const auto list_resp = list_future.get();
    if (list_resp->states.empty() ||
        list_resp->graph_text.find("estop") == std::string::npos) {
      return failStep("phase 6 bridge list_states response invalid");
    }

    if (sm->postEvent("ev.reset") != easy_sm::core::ErrorCode::Ok ||
        !waitUntil([&]() { return sm->currentLeafState() == "idle"; })) {
      return failStep("phase 6 ev.reset -> idle");
    }
    RCLCPP_INFO(host_node->get_logger(),
                "[SelfCheck 6/6] Critical ev.estop, stale-epoch isolation & bridge check OK");

    passed = true;
    teardownAll();
  }

  if (initialized_here && rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return passed ? 0 : 1;
}

}  // 结束 examples 命名空间
}  // 结束 easy_sm 命名空间
