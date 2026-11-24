#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/state_machine.hpp"
#include "easy_sm_msgs/action/execute_task.hpp"
#include "easy_sm_msgs/msg/key_value.hpp"
#include "easy_sm_msgs/msg/state_machine_status.hpp"
#include "easy_sm_msgs/msg/transition_event.hpp"
#include "easy_sm_msgs/srv/get_status.hpp"
#include "easy_sm_msgs/srv/list_states.hpp"
#include "easy_sm_msgs/srv/post_event.hpp"
#include "easy_sm_msgs/srv/switch_task.hpp"
#include "easy_sm_ros/ros_action_state.hpp"
#include "easy_sm_ros/ros_bridge.hpp"
#include "easy_sm_ros/ros_clock.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros_e2e_stubs.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

namespace {

using namespace easy_sm::core;
using namespace easy_sm::ros;
using namespace easy_sm_ros_e2e;

// 用于巡检-充电-深历史恢复与急停场景的 Nav2 动作状态类
class PatrolMoveNavState
    : public RosActionState<nav2_msgs::action::NavigateToPose> {
 public:
  // 构造巡检移动导航状态
  PatrolMoveNavState(StateId id,
                     const RosNodeInterfaces& interfaces,
                     const std::string& action_name)
      : RosActionState<nav2_msgs::action::NavigateToPose>(
            std::move(id), interfaces, action_name) {}

  // 按全局航点编号构造导航目标
  Goal buildGoal(StateContext& ctx) override {
    Goal goal;
    const int wp = ctx.blackboard().getOr<int>("waypoint_idx", 0);
    goal.pose.pose.position.x = static_cast<double>(wp);
    return goal;
  }

  // 导航完成后按当前世代自动触发成功事件
  void onResult(StateContext& ctx, const WrappedResult& result) override {
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
      ctx.postEventIfCurrent(ctx.epoch(),
                             Event::make(builtin::kEventStateSucceeded));
    } else {
      ctx.postEventIfCurrent(ctx.epoch(),
                             Event::make(builtin::kEventStateFailed));
    }
  }
};

// 测试执行器自旋线程 RAII 守护类，确保断言提前返回时线程安全汇合
class SpinThreadGuard {
 public:
  // 构造守护类并绑定停止标志与执行器自旋线程
  SpinThreadGuard(std::atomic<bool>& running_flag, std::thread spin_thread)
      : running_flag_(running_flag), spin_thread_(std::move(spin_thread)) {}

  // 析构时通知退出并汇合自旋线程
  ~SpinThreadGuard() { stop(); }

  // 显式停止并汇合自旋线程
  void stop() {
    running_flag_.store(false);
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
  }

 private:
  // 线程循环运行标志引用
  std::atomic<bool>& running_flag_;

  // 后台执行器自旋线程对象
  std::thread spin_thread_;
};

// 场景 1：巡检 -> Nav2 航点导航 -> 低电量充电 -> Deep History 恢复（用例 E2E-T4-01）
TEST(Tier4_RosScenarios, E2E_T4_01_PatrolNav2LowBatteryDeepResume) {
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("e2e_t4_01_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("e2e_t4_01_client");
  StubNavigateToPoseServer nav_stub(host, "e2e_t4_01_nav");
  nav_stub.exec_delay_ms.store(120);

  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addCompositeState("patrol", "patrol/moving", HistoryMode::Deep)
      .addState(std::make_shared<PatrolMoveNavState>(
                    "patrol/moving", RosNodeInterfaces(host), "e2e_t4_01_nav"),
                "patrol")
      .addLambdaState("patrol/inspect",
                      [](LambdaState& s) {
                        s.onEnter([](StateContext& ctx) {
                          int idx = ctx.blackboard().getOr<int>("waypoint_idx",
                                                                0);
                          ctx.blackboard().setGlobal<int>("waypoint_idx",
                                                          idx + 1);
                        });
                        s.onUpdate([](StateContext&, Duration) {
                          return UpdateResult::Succeeded;
                        });
                      },
                      "patrol")
      .addLambdaState("charging", [](LambdaState&) {})
      .addLambdaState("estop", [](LambdaState&) {})
      .setInitialState("idle")
      .addTransition("idle", "ev.start_patrol", "patrol")
      .onDone("patrol/moving", "patrol/inspect")
      .onDone("patrol/inspect", "patrol/moving")
      .addTransition("patrol", "ev.low_battery", "charging")
      .addTransition("charging", "ev.charged", "patrol")
      .addGlobalTransition("ev.estop", "estop");

  auto sm = builder.build();
  sm->blackboard()->set<int>("waypoint_idx", 0);
  RosStateMachineBridge bridge(host, std::move(sm));
  bridge.start();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(host);
  exec.add_node(client);
  std::atomic<bool> spinning{true};
  SpinThreadGuard spin_guard(
      spinning, std::thread([&]() {
        while (spinning.load() && rclcpp::ok()) {
          exec.spin_some();
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
      }));

  std::mutex tr_mtx;
  std::vector<std::string> visited_to;
  auto tr_sub = client->create_subscription<easy_sm_msgs::msg::TransitionEvent>(
      "/e2e_t4_01_host/transitions", 20,
      [&](const easy_sm_msgs::msg::TransitionEvent::SharedPtr msg) {
        if (msg->accepted) {
          std::lock_guard<std::mutex> lock(tr_mtx);
          visited_to.push_back(msg->to_state);
        }
      });

  auto post_cli = client->create_client<easy_sm_msgs::srv::PostEvent>(
      "/e2e_t4_01_host/post_event");
  auto st_cli = client->create_client<easy_sm_msgs::srv::GetStatus>(
      "/e2e_t4_01_host/get_status");
  ASSERT_TRUE(post_cli->wait_for_service(std::chrono::seconds(3)));

  auto send_ev = [&](const std::string& ev) {
    auto req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
    req->event_id = ev;
    req->priority = 1;
    EXPECT_TRUE(post_cli->async_send_request(req).get()->accepted);
  };

  send_ev("ev.start_patrol");
  // 等待完成 wp0 并进入第 2 轮 patrol/moving
  for (int i = 0; i < 80; ++i) {
    if (nav_stub.received_goals.load() >= 2) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_GE(nav_stub.received_goals.load(), 2);

  // 低电量打断第 2 轮导航
  send_ev("ev.low_battery");
  for (int i = 0; i < 50; ++i) {
    auto st = st_cli->async_send_request(
        std::make_shared<easy_sm_msgs::srv::GetStatus::Request>()).get();
    if (st->status.state.leaf_state == "charging") {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_GE(nav_stub.received_cancels.load(), 1);

  // 充满电后 Deep History 恢复直接进入 patrol/moving
  send_ev("ev.charged");
  std::string resumed_leaf;
  for (int i = 0; i < 50; ++i) {
    auto st = st_cli->async_send_request(
        std::make_shared<easy_sm_msgs::srv::GetStatus::Request>()).get();
    resumed_leaf = st->status.state.leaf_state;
    if (resumed_leaf == "patrol/moving") {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(resumed_leaf, "patrol/moving");

  spin_guard.stop();
  bridge.stop();
}

// 场景 2：急停抢占 Nav2 + PendingPreempt 覆盖 + 延迟 Nav2 回调世代隔离（用例 E2E-T4-02）
TEST(Tier4_RosScenarios, E2E_T4_02_EstopPreemptsNav2AndIsolatesDelayedResult) {
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("e2e_t4_02_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("e2e_t4_02_client");
  StubNavigateToPoseServer nav_stub(host, "e2e_t4_02_nav");
  nav_stub.ignore_cancel.store(true);
  nav_stub.delayed_succeed_after_cancel.store(true);
  nav_stub.exec_delay_ms.store(60);

  // 在保持真实取消请求的前提下，于 PendingPreempt 期间持续等待直至超时或被急停覆盖
  class HoldPreemptNavState : public PatrolMoveNavState {
   public:
    // 构造延迟完成抢占清理的导航测试状态
    HoldPreemptNavState(StateId id,
                        const RosNodeInterfaces& interfaces,
                        const std::string& action_name)
        : PatrolMoveNavState(std::move(id), interfaces, action_name) {}

    // 异步清理期间保留挂起微阶段窗口，确保抢占覆盖测试不受线程调度抖动影响
    PreemptCleanupStatus onPreemptUpdate(StateContext& ctx,
                                         Duration dt) override {
      (void)PatrolMoveNavState::onPreemptUpdate(ctx, dt);
      return PreemptCleanupStatus::InProgress;
    }
  };

  StateConfig nav_cfg;
  nav_cfg.preempt_timeout = std::chrono::seconds(2);

  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addState(std::make_shared<HoldPreemptNavState>(
                    "patrol/moving", RosNodeInterfaces(host), "e2e_t4_02_nav"),
                builtin::kRootStateId, nav_cfg)
      .addLambdaState("patrol/inspect", [](LambdaState&) {})
      .addLambdaState("docking", [](LambdaState&) {})
      .addLambdaState("estop", [](LambdaState&) {})
      .setInitialState("patrol/moving")
      .onDone("patrol/moving", "patrol/inspect")
      .addGlobalTransition("ev.estop", "estop")
      .addTransition("estop", "ev.reset", "idle");

  RosStateMachineBridge bridge(host, builder.build());
  bridge.start();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(host);
  exec.add_node(client);
  std::atomic<bool> spinning{true};
  SpinThreadGuard spin_guard(
      spinning, std::thread([&]() {
        while (spinning.load() && rclcpp::ok()) {
          exec.spin_some();
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
      }));

  auto sw_cli = client->create_client<easy_sm_msgs::srv::SwitchTask>(
      "/e2e_t4_02_host/switch_task");
  auto post_cli = client->create_client<easy_sm_msgs::srv::PostEvent>(
      "/e2e_t4_02_host/post_event");
  auto st_cli = client->create_client<easy_sm_msgs::srv::GetStatus>(
      "/e2e_t4_02_host/get_status");
  ASSERT_TRUE(sw_cli->wait_for_service(std::chrono::seconds(3)));

  for (int i = 0; i < 30 && nav_stub.received_goals.load() == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  ASSERT_GE(nav_stub.received_goals.load(), 1);

  // 异步发起切换至 docking 并等待进入 PendingPreempt 微阶段
  auto sw_req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
  sw_req->target_state = "docking";
  sw_req->preempt_policy = 1;
  auto sw_fut = sw_cli->async_send_request(sw_req);

  bool is_preempting = false;
  for (int i = 0; i < 40; ++i) {
    auto st = st_cli->async_send_request(
        std::make_shared<easy_sm_msgs::srv::GetStatus::Request>()).get();
    if (st->status.state.is_preempting) {
      is_preempting = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  ASSERT_TRUE(is_preempting);

  // 发送 Critical 急停立即覆盖 PendingPreempt
  auto estop_req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
  estop_req->event_id = "ev.estop";
  estop_req->priority =
      easy_sm_msgs::srv::PostEvent::Request::PRIORITY_CRITICAL;
  EXPECT_TRUE(post_cli->async_send_request(estop_req).get()->accepted);

  // 等待 Nav2 延迟 SUCCEEDED 到达并确认停留在 estop 且原切换被拒绝
  std::this_thread::sleep_for(std::chrono::milliseconds(450));
  auto st_resp = st_cli->async_send_request(
      std::make_shared<easy_sm_msgs::srv::GetStatus::Request>()).get();
  EXPECT_EQ(st_resp->status.state.leaf_state, "estop");
  ASSERT_EQ(sw_fut.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_FALSE(sw_fut.get()->accepted);

  spin_guard.stop();
  bridge.stop();
}

// 场景 3：LifecycleNode 全生命周期管理与 7 个 ROS 2 接口全流程验证（用例 E2E-T4-03）
TEST(Tier4_RosScenarios, E2E_T4_03_ManagedLifecycleSupervisorEndToEnd) {
  rclcpp_lifecycle::LifecycleNode::SharedPtr lc_node =
      std::make_shared<rclcpp_lifecycle::LifecycleNode>("e2e_t4_03_lc");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("e2e_t4_03_client");

  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("scan_area",
                      [](LambdaState& s) {
                        s.onUpdate([](StateContext&, Duration) {
                          return UpdateResult::Succeeded;
                        });
                      })
      .addLambdaState("standby", [](LambdaState&) {})
      .setInitialState("idle")
      .onDone("scan_area", "standby")
      .addTransition("standby", "ev.home", "idle");

  RosStateMachineBridge bridge(lc_node, builder.build());

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(lc_node->get_node_base_interface());
  exec.add_node(client);
  std::atomic<bool> spinning{true};
  SpinThreadGuard spin_guard(
      spinning, std::thread([&]() {
        while (spinning.load() && rclcpp::ok()) {
          exec.spin_some();
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
      }));

  auto st_cli = client->create_client<easy_sm_msgs::srv::GetStatus>(
      "/e2e_t4_03_lc/get_status");
  auto ls_cli = client->create_client<easy_sm_msgs::srv::ListStates>(
      "/e2e_t4_03_lc/list_states");
  auto sw_cli = client->create_client<easy_sm_msgs::srv::SwitchTask>(
      "/e2e_t4_03_lc/switch_task");
  auto post_cli = client->create_client<easy_sm_msgs::srv::PostEvent>(
      "/e2e_t4_03_lc/post_event");
  auto act_cli =
      rclcpp_action::create_client<easy_sm_msgs::action::ExecuteTask>(
          client, "/e2e_t4_03_lc/execute_task");

  lc_node->configure();
  ASSERT_TRUE(st_cli->wait_for_service(std::chrono::seconds(3)));
  EXPECT_FALSE(st_cli->async_send_request(
      std::make_shared<easy_sm_msgs::srv::GetStatus::Request>())
                   .get()
                   ->status.running);

  lc_node->activate();
  EXPECT_TRUE(st_cli->async_send_request(
      std::make_shared<easy_sm_msgs::srv::GetStatus::Request>())
                  .get()
                  ->status.running);

  auto ls_req = std::make_shared<easy_sm_msgs::srv::ListStates::Request>();
  ls_req->graph_format = "mermaid";
  EXPECT_EQ(ls_cli->async_send_request(ls_req).get()->states.size(), 3u);

  ASSERT_TRUE(act_cli->wait_for_action_server(std::chrono::seconds(3)));
  easy_sm_msgs::action::ExecuteTask::Goal goal;
  goal.target_state = "scan_area";
  goal.timeout_sec = 5.0f;
  auto gh = act_cli->async_send_goal(goal).get();
  ASSERT_NE(gh, nullptr);
  EXPECT_TRUE(act_cli->async_get_result(gh).get().result->success);

  lc_node->deactivate();
  auto post_req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
  post_req->event_id = "ev.home";
  post_req->priority = 1;
  EXPECT_FALSE(post_cli->async_send_request(post_req).get()->accepted);

  lc_node->cleanup();
  lc_node->configure();
  lc_node->activate();
  auto reset_st = st_cli->async_send_request(
      std::make_shared<easy_sm_msgs::srv::GetStatus::Request>()).get();
  EXPECT_EQ(reset_st->status.state.leaf_state, "idle");

  spin_guard.stop();
}

// 场景 6：use_sim_time Gazebo 风格 /clock 驱动任务超时与抢占截止期限（用例 E2E-T4-06）
TEST(Tier4_RosScenarios, E2E_T4_06_SimTimeClockTimeoutsAndPreemptDeadlines) {
  rclcpp::NodeOptions opts;
  opts.append_parameter_override("use_sim_time", true);
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("e2e_t4_06_host", opts);
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("e2e_t4_06_client");
  auto clock_pub =
      client->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);

  // 永不主动结束异步清理的状态
  class StuckSimCleanupState : public StateBase {
   public:
    // 构造卡滞清理状态
    explicit StuckSimCleanupState(StateId id) : StateBase(std::move(id)) {}
    // 请求异步清理
    PreemptAck onPreemptRequested(StateContext&, const std::string&) override {
      return PreemptAck::AsyncCleanup;
    }
    // 持续返回清理进行中
    PreemptCleanupStatus onPreemptUpdate(StateContext&, Duration) override {
      return PreemptCleanupStatus::InProgress;
    }
  };

  StateConfig dock_cfg;
  dock_cfg.timeout = std::chrono::seconds(3);
  StateConfig stuck_cfg;
  stuck_cfg.preempt_timeout = std::chrono::milliseconds(1500);

  StateMachineOptions sm_opts;
  sm_opts.clock = std::make_shared<RosClock>(host);
  StateMachineBuilder builder(sm_opts);
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("approach_dock", [](LambdaState&) {},
                      builtin::kRootStateId, dock_cfg)
      .addLambdaState("dock_timeout", [](LambdaState&) {})
      .addState(std::make_shared<StuckSimCleanupState>("stuck_cleanup"),
                builtin::kRootStateId, stuck_cfg)
      .setInitialState("idle")
      .onTimeout("approach_dock", "dock_timeout");

  RosStateMachineBridge bridge(host, builder.build());
  bridge.start();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(host);
  exec.add_node(client);
  std::atomic<bool> spinning{true};
  SpinThreadGuard spin_guard(
      spinning, std::thread([&]() {
        while (spinning.load() && rclcpp::ok()) {
          exec.spin_some();
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
      }));

  auto sw_cli = client->create_client<easy_sm_msgs::srv::SwitchTask>(
      "/e2e_t4_06_host/switch_task");
  auto st_cli = client->create_client<easy_sm_msgs::srv::GetStatus>(
      "/e2e_t4_06_host/get_status");
  ASSERT_TRUE(sw_cli->wait_for_service(std::chrono::seconds(3)));

  publishSimClock(clock_pub, 100, 0);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  auto sw_req1 = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
  sw_req1->target_state = "approach_dock";
  sw_req1->preempt_policy = 1;
  ASSERT_TRUE(sw_cli->async_send_request(sw_req1).get()->accepted);

  publishSimClock(clock_pub, 102, 500000000u);
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_EQ(st_cli->async_send_request(
      std::make_shared<easy_sm_msgs::srv::GetStatus::Request>())
                .get()
                ->status.state.leaf_state,
            "approach_dock");

  publishSimClock(clock_pub, 103, 200000000u);
  for (int i = 0; i < 40; ++i) {
    if (st_cli->async_send_request(
            std::make_shared<easy_sm_msgs::srv::GetStatus::Request>())
            .get()
            ->status.state.leaf_state == "dock_timeout") {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_EQ(st_cli->async_send_request(
      std::make_shared<easy_sm_msgs::srv::GetStatus::Request>())
                .get()
                ->status.state.leaf_state,
            "dock_timeout");

  publishSimClock(clock_pub, 104, 0);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  auto sw_req2 = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
  sw_req2->target_state = "stuck_cleanup";
  sw_req2->preempt_policy = 1;
  ASSERT_TRUE(sw_cli->async_send_request(sw_req2).get()->accepted);

  auto sw_req3 = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
  sw_req3->target_state = "idle";
  sw_req3->preempt_policy = 1;
  auto fut3 = sw_cli->async_send_request(sw_req3);

  // 确保在仿真时间 104.0s 时已进入 PendingPreempt 微阶段后再推进 /clock
  bool entered_preempt = false;
  for (int i = 0; i < 40; ++i) {
    auto st = st_cli->async_send_request(
        std::make_shared<easy_sm_msgs::srv::GetStatus::Request>()).get();
    if (st->status.state.is_preempting) {
      entered_preempt = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  ASSERT_TRUE(entered_preempt);

  publishSimClock(clock_pub, 105, 0);
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_TRUE(st_cli->async_send_request(
      std::make_shared<easy_sm_msgs::srv::GetStatus::Request>())
                  .get()
                  ->status.state.is_preempting);

  publishSimClock(clock_pub, 105, 600000000u);
  ASSERT_EQ(fut3.wait_for(std::chrono::seconds(3)), std::future_status::ready);
  EXPECT_TRUE(fut3.get()->accepted);

  spin_guard.stop();
  bridge.stop();
}

// 场景 7：多客户端高并发 HMI 压测（PostEvent/SwitchTask/ExecuteTask/GetStatus）（用例 E2E-T4-07）
TEST(Tier4_RosScenarios, E2E_T4_07_HighConcurrencyMultiClientHmiStress) {
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("e2e_t4_07_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("e2e_t4_07_client");

  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("task_a",
                      [](LambdaState& s) {
                        s.onUpdate([](StateContext&, Duration) {
                          return UpdateResult::Running;
                        });
                      })
      .addLambdaState("task_b",
                      [](LambdaState& s) {
                        s.onPreemptRequested([](StateContext&,
                                                const std::string&) {
                          return PreemptAck::AsyncCleanup;
                        }).onPreemptUpdate([](StateContext&, Duration) {
                          return PreemptCleanupStatus::CleanedUp;
                        });
                      })
      .addLambdaState("estop", [](LambdaState&) {})
      .setInitialState("idle")
      .addTransition("idle", "ev.a", "task_a")
      .addTransition("task_a", "ev.b", "task_b")
      .addGlobalTransition("ev.estop", "estop");

  auto sm = builder.build();
  sm->blackboard()->set<int>("fleet_id", 101);
  RosStateMachineBridge bridge(host, std::move(sm));
  bridge.start();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(host);
  exec.add_node(client);
  std::atomic<bool> spinning{true};
  SpinThreadGuard spin_guard(
      spinning, std::thread([&]() {
        while (spinning.load() && rclcpp::ok()) {
          exec.spin_some();
          std::this_thread::sleep_for(std::chrono::milliseconds(3));
        }
      }));

  auto post_cli = client->create_client<easy_sm_msgs::srv::PostEvent>(
      "/e2e_t4_07_host/post_event");
  auto sw_cli = client->create_client<easy_sm_msgs::srv::SwitchTask>(
      "/e2e_t4_07_host/switch_task");
  auto st_cli = client->create_client<easy_sm_msgs::srv::GetStatus>(
      "/e2e_t4_07_host/get_status");
  auto ls_cli = client->create_client<easy_sm_msgs::srv::ListStates>(
      "/e2e_t4_07_host/list_states");
  ASSERT_TRUE(post_cli->wait_for_service(std::chrono::seconds(3)));

  std::atomic<bool> run_stress{true};
  std::atomic<int> status_ok{0};
  std::thread t1([&]() {
    for (int i = 0; i < 30 && run_stress.load(); ++i) {
      auto req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
      req->event_id = (i % 2 == 0) ? "ev.a" : "ev.b";
      req->priority = static_cast<uint8_t>(i % 3);
      (void)post_cli->async_send_request(req).wait_for(
          std::chrono::milliseconds(500));
    }
  });
  std::thread t2([&]() {
    for (int i = 0; i < 20 && run_stress.load(); ++i) {
      auto req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
      req->target_state = (i % 2 == 0) ? "task_a" : "task_b";
      req->preempt_policy = 1;
      (void)sw_cli->async_send_request(req).wait_for(
          std::chrono::milliseconds(500));
    }
  });
  std::thread t3([&]() {
    for (int i = 0; i < 30 && run_stress.load(); ++i) {
      auto req = std::make_shared<easy_sm_msgs::srv::GetStatus::Request>();
      req->include_blackboard = true;
      auto fut = st_cli->async_send_request(req);
      if (fut.wait_for(std::chrono::milliseconds(500)) ==
          std::future_status::ready) {
        status_ok.fetch_add(1);
      }
      auto ls_req = std::make_shared<easy_sm_msgs::srv::ListStates::Request>();
      ls_req->graph_format = "mermaid";
      (void)ls_cli->async_send_request(ls_req).wait_for(
          std::chrono::milliseconds(500));
    }
  });

  t1.join();
  t2.join();
  run_stress.store(false);
  t3.join();
  EXPECT_GE(status_ok.load(), 10);

  auto final_req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
  final_req->target_state = "idle";
  final_req->preempt_policy =
      easy_sm_msgs::srv::SwitchTask::Request::PREEMPT_FORCE_IMMEDIATE;
  auto final_resp = sw_cli->async_send_request(final_req).get();
  EXPECT_TRUE(final_resp->accepted);

  spin_guard.stop();
  bridge.stop();
}

}  // 结束匿名命名空间
