#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/hooks.hpp"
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
#include "easy_sm_ros/ros_logger.hpp"
#include "easy_sm_ros/ros_service_state.hpp"
#include "easy_sm_ros/ros_state_base.hpp"
#include "easy_sm_ros/sm_node.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros_e2e_stubs.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace {

using namespace easy_sm::core;
using namespace easy_sm::ros;
using namespace easy_sm_ros_e2e;

// 用于验证 RosActionState 抢占后延迟结果被 ExecutionEpoch 拦截的 Nav2 测试状态
class PairwiseNavState
    : public RosActionState<nav2_msgs::action::NavigateToPose> {
 public:
  // 构造 Nav2 测试动作状态
  PairwiseNavState(StateId id,
                   const RosNodeInterfaces& interfaces,
                   const std::string& action_name,
                   std::shared_ptr<std::atomic<ExecutionEpoch> > captured_epoch,
                   std::shared_ptr<std::atomic<int> > stale_drop_count)
      : RosActionState<nav2_msgs::action::NavigateToPose>(
            std::move(id), interfaces, action_name),
        captured_epoch_(std::move(captured_epoch)),
        stale_drop_count_(std::move(stale_drop_count)) {}

  // 进入状态时记录执行世代并发送目标
  void onEnter(StateContext& ctx) override {
    captured_epoch_->store(ctx.epoch());
    RosActionState<nav2_msgs::action::NavigateToPose>::onEnter(ctx);
  }

  // 构造导航目标
  Goal buildGoal(StateContext&) override { return Goal(); }

  // 结果回调通过 postEventIfCurrent 防串扰
  void onResult(StateContext& ctx, const WrappedResult&) override {
    if (!ctx.postEventIfCurrent(ctx.epoch(), Event::make("ev.nav_done"))) {
      stale_drop_count_->fetch_add(1);
    }
  }

 private:
  // 捕获到的初始执行世代号
  std::shared_ptr<std::atomic<ExecutionEpoch> > captured_epoch_;

  // 统计过期结果被丢弃次数
  std::shared_ptr<std::atomic<int> > stale_drop_count_;
};

// 验证 ExecutionEpoch 双重核验与 RosActionState 抢占协同（用例 E2E-T3-06）
TEST(Tier3_RosPairwise, E2E_T3_06_EpochIsolationWithActionPreemption) {
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("e2e_t3_06_host");
  StubNavigateToPoseServer stub(host, "e2e_t3_06_nav");
  stub.delayed_succeed_after_cancel.store(true);
  stub.exec_delay_ms.store(60);

  std::shared_ptr<std::atomic<ExecutionEpoch> > cap_epoch =
      std::make_shared<std::atomic<ExecutionEpoch> >(0);
  std::shared_ptr<std::atomic<int> > drop_count =
      std::make_shared<std::atomic<int> >(0);

  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<PairwiseNavState>(
          "nav_state", RosNodeInterfaces(host), "e2e_t3_06_nav", cap_epoch,
          drop_count))
      .addLambdaState("standby", [](LambdaState&) {})
      .addLambdaState("bad_next", [](LambdaState&) {})
      .setInitialState("nav_state")
      .addTransition("nav_state", "ev.nav_done", "bad_next")
      .addTransition("standby", "ev.nav_done", "bad_next")
      .addTransition("standby", "ev.stale_done", "bad_next");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int i = 0; i < 30 && stub.received_goals.load() == 0; ++i) {
    rclcpp::spin_some(host);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  const ExecutionEpoch old_e1 = cap_epoch->load();
  ASSERT_GT(old_e1, 0u);

  // 切换到 standby 后验证旧世代投递失败且延迟 SUCCEEDED 被丢弃
  std::future<ErrorCode> sw_fut =
      sm->switchTaskAsync("standby", PreemptPolicy::Graceful);
  for (int i = 0; i < 40 && sm->currentLeafState() != "standby"; ++i) {
    rclcpp::spin_some(host);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(sw_fut.get(), ErrorCode::Ok);
  EXPECT_FALSE(sm->postEventIfCurrent(old_e1, Event::make("ev.stale_done")));

  for (int i = 0; i < 40; ++i) {
    rclcpp::spin_some(host);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(sm->currentLeafState(), "standby");
}

// 验证 KeyValue[] 类型转换与 ~/switch_task / ~/get_status / ~/post_event 闭环（用例 E2E-T3-11）
TEST(Tier3_RosPairwise, E2E_T3_11_KeyValueRoundtripAndValidation) {
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("e2e_t3_11_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("e2e_t3_11_client");

  bool seen_flag = false;
  int seen_count = 0;
  int64_t seen_big_id = 0;
  double seen_gain = 0.0;
  std::string seen_label;

  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState(
          "work",
          [&](LambdaState& s) {
            s.onEnter([&](StateContext& ctx) {
              const Event* trig = ctx.triggerEvent();
              if (trig != nullptr && trig->payload != nullptr) {
                seen_flag = trig->payload->getOr<bool>("flag", false);
                seen_count = trig->payload->getOr<int>("count", 0);
                seen_big_id = trig->payload->getOr<int64_t>("big_id", 0);
                seen_gain = trig->payload->getOr<double>("gain", 0.0);
                seen_label = trig->payload->getOr<std::string>("label", "");
                ctx.blackboard().setGlobal<bool>("flag", seen_flag);
                ctx.blackboard().setGlobal<int>("count", seen_count);
                ctx.blackboard().setGlobal<double>("gain", seen_gain);
                ctx.blackboard().setGlobal<std::string>("label", seen_label);
              }
            });
          })
      .setInitialState("idle");

  RosStateMachineBridge bridge(host, builder.build());
  bridge.start();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(host);
  exec.add_node(client);
  std::atomic<bool> spinning{true};
  std::thread spin_thread([&]() {
    while (spinning.load() && rclcpp::ok()) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  });

  auto sw_cli = client->create_client<easy_sm_msgs::srv::SwitchTask>(
      "/e2e_t3_11_host/switch_task");
  auto st_cli = client->create_client<easy_sm_msgs::srv::GetStatus>(
      "/e2e_t3_11_host/get_status");
  auto post_cli = client->create_client<easy_sm_msgs::srv::PostEvent>(
      "/e2e_t3_11_host/post_event");
  ASSERT_TRUE(sw_cli->wait_for_service(std::chrono::seconds(3)));

  auto make_kv = [](const std::string& k, const std::string& v,
                    const std::string& h) {
    easy_sm_msgs::msg::KeyValue kv;
    kv.key = k;
    kv.value = v;
    kv.type_hint = h;
    return kv;
  };

  auto sw_req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
  sw_req->target_state = "work";
  sw_req->preempt_policy =
      easy_sm_msgs::srv::SwitchTask::Request::PREEMPT_GRACEFUL;
  sw_req->params.push_back(make_kv("flag", "true", "bool"));
  sw_req->params.push_back(make_kv("count", "42", "int"));
  sw_req->params.push_back(make_kv("big_id", "9000000000", "int64"));
  sw_req->params.push_back(make_kv("gain", "2.5", "double"));
  sw_req->params.push_back(make_kv("label", "zone_a", "string"));

  auto sw_resp = sw_cli->async_send_request(sw_req).get();
  EXPECT_TRUE(sw_resp->accepted);
  EXPECT_EQ(sw_resp->previous_state, "idle");
  EXPECT_EQ(sw_resp->error_code, 0);
  EXPECT_TRUE(seen_flag);
  EXPECT_EQ(seen_count, 42);
  EXPECT_EQ(seen_big_id, 9000000000LL);
  EXPECT_DOUBLE_EQ(seen_gain, 2.5);
  EXPECT_EQ(seen_label, "zone_a");

  auto st_req1 = std::make_shared<easy_sm_msgs::srv::GetStatus::Request>();
  st_req1->include_blackboard = true;
  auto st_resp1 = st_cli->async_send_request(st_req1).get();
  EXPECT_FALSE(st_resp1->blackboard_summary.empty());

  auto st_req2 = std::make_shared<easy_sm_msgs::srv::GetStatus::Request>();
  st_req2->include_blackboard = false;
  auto st_resp2 = st_cli->async_send_request(st_req2).get();
  EXPECT_TRUE(st_resp2->blackboard_summary.empty());

  auto bad_req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
  bad_req->event_id = "ev.x";
  bad_req->priority = 1;
  bad_req->params.push_back(make_kv("bad_num", "not_int", "int"));
  auto bad_resp = post_cli->async_send_request(bad_req).get();
  EXPECT_FALSE(bad_resp->accepted);
  EXPECT_EQ(bad_resp->error_code,
            static_cast<int32_t>(ErrorCode::InvalidArgument));

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

// 验证 LifecycleNode 完整生命周期映射与 TransientLocal 延迟订阅（用例 E2E-T3-12）
TEST(Tier3_RosPairwise, E2E_T3_12_LifecycleBridgeAndTransientLocal) {
  rclcpp_lifecycle::LifecycleNode::SharedPtr lc_node =
      std::make_shared<rclcpp_lifecycle::LifecycleNode>("e2e_t3_12_lc");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("e2e_t3_12_client");

  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addCompositeState("patrol", "patrol/a", HistoryMode::Deep)
      .addLambdaState("patrol/a", [](LambdaState&) {}, "patrol")
      .addLambdaState("patrol/b", [](LambdaState&) {}, "patrol")
      .setInitialState("idle")
      .addTransition("idle", "ev.patrol", "patrol")
      .addTransition("patrol/a", "ev.next", "patrol/b");

  RosStateMachineBridge bridge(lc_node, builder.build());

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(lc_node->get_node_base_interface());
  exec.add_node(client);
  std::atomic<bool> spinning{true};
  std::thread spin_thread([&]() {
    while (spinning.load() && rclcpp::ok()) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  });

  auto st_cli = client->create_client<easy_sm_msgs::srv::GetStatus>(
      "/e2e_t3_12_lc/get_status");
  auto post_cli = client->create_client<easy_sm_msgs::srv::PostEvent>(
      "/e2e_t3_12_lc/post_event");
  auto sw_cli = client->create_client<easy_sm_msgs::srv::SwitchTask>(
      "/e2e_t3_12_lc/switch_task");

  // 配置并激活前运行标志为 false
  lc_node->configure();
  ASSERT_TRUE(st_cli->wait_for_service(std::chrono::seconds(3)));
  auto st_req = std::make_shared<easy_sm_msgs::srv::GetStatus::Request>();
  EXPECT_FALSE(st_cli->async_send_request(st_req).get()->status.running);

  // 激活后切换至 patrol/b，验证迟到订阅者能收到 TransientLocal 状态
  lc_node->activate();
  auto sw_req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
  sw_req->target_state = "patrol/b";
  sw_req->preempt_policy = 1;
  EXPECT_TRUE(sw_cli->async_send_request(sw_req).get()->accepted);

  std::atomic<bool> got_patrol_b{false};
  rclcpp::QoS latched_qos(1);
  latched_qos.transient_local().reliable();
  auto sub = client->create_subscription<easy_sm_msgs::msg::StateMachineStatus>(
      "/e2e_t3_12_lc/status", latched_qos,
      [&](const easy_sm_msgs::msg::StateMachineStatus::SharedPtr msg) {
        if (msg->running && msg->state.leaf_state == "patrol/b") {
          got_patrol_b.store(true);
        }
      });
  for (int i = 0; i < 40 && !got_patrol_b.load(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_TRUE(got_patrol_b.load());

  // 停用后 post_event 返回 NotStarted
  lc_node->deactivate();
  auto p_req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
  p_req->event_id = "ev.patrol";
  p_req->priority = 1;
  auto p_resp = post_cli->async_send_request(p_req).get();
  EXPECT_FALSE(p_resp->accepted);
  EXPECT_EQ(p_resp->error_code, static_cast<int32_t>(ErrorCode::NotStarted));

  // cleanup -> configure -> activate 后状态机重置回 idle
  lc_node->cleanup();
  lc_node->configure();
  lc_node->activate();
  auto reset_st = st_cli->async_send_request(st_req).get();
  EXPECT_TRUE(reset_st->status.running);
  EXPECT_EQ(reset_st->status.state.leaf_state, "idle");

  spinning.store(false);
  spin_thread.join();
}

// 验证 use_sim_time RosClock + StateConfig::timeout + Bridge 同步（用例 E2E-T3-13）
TEST(Tier3_RosPairwise, E2E_T3_13_SimTimeClockTimeoutWithBridge) {
  rclcpp::NodeOptions opts;
  opts.append_parameter_override("use_sim_time", true);
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("e2e_t3_13_host", opts);
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("e2e_t3_13_client");
  auto clock_pub =
      client->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);

  StateConfig wait_cfg;
  wait_cfg.timeout = std::chrono::seconds(2);

  StateMachineOptions sm_opts;
  sm_opts.clock = std::make_shared<RosClock>(host);
  StateMachineBuilder builder(sm_opts);
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("wait_sim", [](LambdaState&) {}, builtin::kRootStateId,
                      wait_cfg)
      .addLambdaState("timed_out", [](LambdaState&) {})
      .setInitialState("idle")
      .onTimeout("wait_sim", "timed_out");

  RosStateMachineBridge bridge(host, builder.build());
  bridge.start();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(host);
  exec.add_node(client);
  std::atomic<bool> spinning{true};
  std::thread spin_thread([&]() {
    while (spinning.load() && rclcpp::ok()) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  });

  auto sw_cli = client->create_client<easy_sm_msgs::srv::SwitchTask>(
      "/e2e_t3_13_host/switch_task");
  auto st_cli = client->create_client<easy_sm_msgs::srv::GetStatus>(
      "/e2e_t3_13_host/get_status");
  ASSERT_TRUE(sw_cli->wait_for_service(std::chrono::seconds(3)));

  publishSimClock(clock_pub, 100, 0);
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  auto sw_req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
  sw_req->target_state = "wait_sim";
  sw_req->preempt_policy = 1;
  ASSERT_TRUE(sw_cli->async_send_request(sw_req).get()->accepted);

  // 冻结 /clock 400ms 墙钟时间，状态不应超时
  std::this_thread::sleep_for(std::chrono::milliseconds(400));
  auto st_req = std::make_shared<easy_sm_msgs::srv::GetStatus::Request>();
  EXPECT_EQ(st_cli->async_send_request(st_req).get()->status.state.leaf_state,
            "wait_sim");

  publishSimClock(clock_pub, 101, 500000000u);
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_EQ(st_cli->async_send_request(st_req).get()->status.state.leaf_state,
            "wait_sim");

  publishSimClock(clock_pub, 102, 200000000u);
  std::string leaf;
  for (int i = 0; i < 40; ++i) {
    leaf = st_cli->async_send_request(st_req).get()->status.state.leaf_state;
    if (leaf == "timed_out") {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  EXPECT_EQ(leaf, "timed_out");

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

// 验证 Bridge 拦截器拒绝与放行均准确反映在 ~/transitions 话题（用例 E2E-T3-14）
TEST(Tier3_RosPairwise, E2E_T3_14_InterceptorAuditOnTransitionsTopic) {
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("e2e_t3_14_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("e2e_t3_14_client");

  // 拒绝 ev.blocked 的拦截器类
  class BlockInterceptor : public ITransitionInterceptor {
   public:
    // 拦截判断函数
    InterceptDecision beforeTransition(const TransitionRule&,
                                       const StateContext&,
                                       const Event& ev) override {
      if (ev.id == "ev.blocked") {
        return InterceptDecision(false, "safety_lock");
      }
      return InterceptDecision(true);
    }
  };

  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("running_task", [](LambdaState&) {})
      .setInitialState("idle")
      .addTransition("idle", "ev.blocked", "running_task")
      .addTransition("idle", "ev.allow", "running_task")
      .addInterceptor(std::make_shared<BlockInterceptor>());

  RosStateMachineBridge bridge(host, builder.build());
  bridge.start();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(host);
  exec.add_node(client);
  std::atomic<bool> spinning{true};
  std::thread spin_thread([&]() {
    while (spinning.load() && rclcpp::ok()) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  });

  std::mutex mtx;
  std::vector<easy_sm_msgs::msg::TransitionEvent> events;
  auto sub = client->create_subscription<easy_sm_msgs::msg::TransitionEvent>(
      "/e2e_t3_14_host/transitions", 10,
      [&](const easy_sm_msgs::msg::TransitionEvent::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mtx);
        events.push_back(*msg);
      });

  auto post_cli = client->create_client<easy_sm_msgs::srv::PostEvent>(
      "/e2e_t3_14_host/post_event");
  ASSERT_TRUE(post_cli->wait_for_service(std::chrono::seconds(3)));

  auto req1 = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
  req1->event_id = "ev.blocked";
  req1->priority = 1;
  (void)post_cli->async_send_request(req1).get();

  auto req2 = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
  req2->event_id = "ev.allow";
  req2->priority = 1;
  (void)post_cli->async_send_request(req2).get();

  for (int i = 0; i < 60; ++i) {
    {
      std::lock_guard<std::mutex> lock(mtx);
      if (events.size() >= 2u) {
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  std::lock_guard<std::mutex> lock(mtx);
  ASSERT_GE(events.size(), 2u);
  EXPECT_FALSE(events[0].accepted);
  EXPECT_EQ(events[0].event_id, "ev.blocked");
  EXPECT_EQ(events[0].reason, "safety_lock");
  EXPECT_TRUE(events[1].accepted);
  EXPECT_EQ(events[1].event_id, "ev.allow");
  EXPECT_EQ(events[1].from_state, "idle");
  EXPECT_EQ(events[1].to_state, "running_task");

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

// 验证 CallbackGroup 隔离下 ~/execute_task 取消与超时行为（用例 E2E-T3-15）
TEST(Tier3_RosPairwise, E2E_T3_15_CallbackGroupAndExecuteTaskCancelTimeout) {
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("e2e_t3_15_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("e2e_t3_15_client");

  // 需 2 步异步清理的长时间任务状态
  class LongJobState : public StateBase {
   public:
    // 构造长任务状态
    explicit LongJobState(StateId id) : StateBase(std::move(id)) {}
    // 进入状态重置清理步数
    void onEnter(StateContext&) override { clean_ticks_ = 0; }
    // 保持运行态
    UpdateResult onUpdate(StateContext&, Duration) override {
      return UpdateResult::Running;
    }
    // 抢占请求返回 AsyncCleanup
    PreemptAck onPreemptRequested(StateContext&, const std::string&) override {
      return PreemptAck::AsyncCleanup;
    }
    // 两步后完成清理
    PreemptCleanupStatus onPreemptUpdate(StateContext&, Duration) override {
      ++clean_ticks_;
      return clean_ticks_ >= 2 ? PreemptCleanupStatus::CleanedUp
                               : PreemptCleanupStatus::InProgress;
    }

   private:
    // 已执行清理步数
    int clean_ticks_{0};
  };

  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addState(std::make_shared<LongJobState>("long_job"))
      .setInitialState("idle");

  RosStateMachineBridge bridge(host, builder.build());
  bridge.start();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(host);
  exec.add_node(client);
  std::atomic<bool> spinning{true};
  std::thread spin_thread([&]() {
    while (spinning.load() && rclcpp::ok()) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  });

  auto act_cli =
      rclcpp_action::create_client<easy_sm_msgs::action::ExecuteTask>(
          client, "/e2e_t3_15_host/execute_task");
  ASSERT_TRUE(act_cli->wait_for_action_server(std::chrono::seconds(3)));

  // 第 1 个目标：接收反馈后取消
  std::atomic<bool> got_fb{false};
  rclcpp_action::Client<easy_sm_msgs::action::ExecuteTask>::SendGoalOptions
      send_opts;
  send_opts.feedback_callback =
      [&](rclcpp_action::ClientGoalHandle<
              easy_sm_msgs::action::ExecuteTask>::SharedPtr,
          const std::shared_ptr<
              const easy_sm_msgs::action::ExecuteTask::Feedback>& fb) {
        if (fb->current_state.leaf_state == "long_job") {
          got_fb.store(true);
        }
      };

  easy_sm_msgs::action::ExecuteTask::Goal g1;
  g1.target_state = "long_job";
  g1.timeout_sec = 5.0f;
  auto gh1 = act_cli->async_send_goal(g1, send_opts).get();
  ASSERT_NE(gh1, nullptr);
  for (int i = 0; i < 40 && !got_fb.load(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_TRUE(got_fb.load());
  (void)act_cli->async_cancel_goal(gh1).get();
  auto res1 = act_cli->async_get_result(gh1).get();
  EXPECT_FALSE(res1.result->success);

  // 第 2 个目标：0.25s 超时
  easy_sm_msgs::action::ExecuteTask::Goal g2;
  g2.target_state = "long_job";
  g2.timeout_sec = 0.25f;
  auto gh2 = act_cli->async_send_goal(g2).get();
  ASSERT_NE(gh2, nullptr);
  auto res2 = act_cli->async_get_result(gh2).get();
  EXPECT_FALSE(res2.result->success);
  EXPECT_EQ(res2.result->error_code,
            static_cast<int32_t>(ErrorCode::Timeout));

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

// 验证 RosServiceState 多轮超时清理与过期回复隔离（用例 E2E-T3-16）
TEST(Tier3_RosPairwise, E2E_T3_16_ServiceStateTimeoutAndLateFlushIsolation) {
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("e2e_t3_16_node");
  StubSetBoolServer stub(node, "e2e_t3_16_srv");
  stub.response_delay_ms.store(350);

  // 每次服务响应计数（仅允许当前世代计入）
  class CycleSvcState : public RosServiceState<std_srvs::srv::SetBool> {
   public:
    // 构造多轮服务测试状态
    CycleSvcState(StateId id,
                  const RosNodeInterfaces& interfaces,
                  const std::string& srv_name,
                  std::atomic<int>& stale_count)
        : RosServiceState<std_srvs::srv::SetBool>(std::move(id), interfaces,
                                                  srv_name),
          stale_count_(stale_count) {}
    // 构造服务请求
    std::shared_ptr<Request> buildRequest(StateContext&) override {
      auto req = std::make_shared<Request>();
      req->data = true;
      return req;
    }
    // 响应回调校验执行世代
    void onResponse(StateContext& ctx,
                    const std::shared_ptr<Response>&) override {
      if (!ctx.postEventIfCurrent(ctx.epoch(), Event::make("ev.svc_ok"))) {
        stale_count_.fetch_add(1);
      }
    }

   private:
    // 过期回复计数引用
    std::atomic<int>& stale_count_;
  };

  std::atomic<int> stale_count{0};
  StateConfig svc_cfg;
  svc_cfg.timeout = std::chrono::milliseconds(100);

  StateMachineBuilder builder;
  builder
      .addLambdaState("idle", [](LambdaState&) {})
      .addState(std::make_shared<CycleSvcState>("svc", RosNodeInterfaces(node),
                                                "e2e_t3_16_srv", stale_count),
                builtin::kRootStateId, svc_cfg)
      .addLambdaState("svc_failed", [](LambdaState&) {})
      .setInitialState("idle")
      .addTransition("idle", "ev.call", "svc")
      .onTimeout("svc", "svc_failed")
      .addTransition("svc_failed", "ev.reset", "idle");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int cycle = 0; cycle < 5; ++cycle) {
    ASSERT_EQ(sm->postEvent("ev.call"), ErrorCode::Ok);
    for (int i = 0; i < 25 && sm->currentLeafState() != "svc_failed"; ++i) {
      rclcpp::spin_some(node);
      sm->tick();
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    ASSERT_EQ(sm->currentLeafState(), "svc_failed");
    ASSERT_EQ(sm->postEvent("ev.reset"), ErrorCode::Ok);
    sm->tick();
    ASSERT_EQ(sm->currentLeafState(), "idle");
  }

  for (int i = 0; i < 40; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(sm->currentLeafState(), "idle");
}

// 验证 ~/list_states 导出 Mermaid、DOT 与处理未知格式（用例 E2E-T3-17）
TEST(Tier3_RosPairwise, E2E_T3_17_ListStatesGraphExportersAndInvalidFormat) {
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("e2e_t3_17_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("e2e_t3_17_client");

  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addCompositeState("patrol", "patrol/moving", HistoryMode::Deep)
      .addLambdaState("patrol/moving", [](LambdaState&) {}, "patrol")
      .addLambdaState("patrol/inspect", [](LambdaState&) {}, "patrol")
      .addLambdaState("estop", [](LambdaState&) {})
      .setInitialState("idle");

  RosStateMachineBridge bridge(host, builder.build());
  bridge.start();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(host);
  exec.add_node(client);
  std::atomic<bool> spinning{true};
  std::thread spin_thread([&]() {
    while (spinning.load() && rclcpp::ok()) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  });

  auto ls_cli = client->create_client<easy_sm_msgs::srv::ListStates>(
      "/e2e_t3_17_host/list_states");
  ASSERT_TRUE(ls_cli->wait_for_service(std::chrono::seconds(3)));

  auto call_fmt = [&](const std::string& fmt) {
    auto req = std::make_shared<easy_sm_msgs::srv::ListStates::Request>();
    req->graph_format = fmt;
    return ls_cli->async_send_request(req).get();
  };

  auto m_resp = call_fmt("mermaid");
  EXPECT_EQ(m_resp->states.size(), 5u);
  EXPECT_NE(m_resp->graph_text.find("stateDiagram-v2"), std::string::npos);

  auto d_resp = call_fmt("dot");
  EXPECT_EQ(d_resp->states.size(), 5u);
  EXPECT_NE(d_resp->graph_text.find("digraph"), std::string::npos);
  if (std::system("command -v dot >/dev/null 2>&1") == 0) {
    const std::string dot_file = "/tmp/easy_sm_e2e_t3_17.dot";
    {
      std::ofstream ofs(dot_file.c_str());
      ofs << d_resp->graph_text;
    }
    const std::string cmd = "dot -Tsvg " + dot_file + " -o /dev/null";
    EXPECT_EQ(std::system(cmd.c_str()), 0);
    std::remove(dot_file.c_str());
  }

  auto u_resp = call_fmt("yaml_unknown");
  EXPECT_EQ(u_resp->states.size(), 5u);

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

// 验证 RosStateBase 话题订阅、RosLogger 格式安全与 sm_node 独立节点封装（用例 E2E-T3-18）
TEST(Tier3_RosPairwise, E2E_T3_18_RosStateBaseLoggerAndSmNode) {
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("e2e_t3_18_client");

  // 监听低电量话题并安全记录格式串的状态类
  class BatteryWatcherState : public RosStateBase {
   public:
    // 构造电量监控状态并创建话题订阅
    BatteryWatcherState(StateId id,
                        const RosNodeInterfaces& interfaces,
                        const std::string& topic_name)
        : RosStateBase(std::move(id), interfaces) {
      sub_ = rclcpp::create_subscription<std_msgs::msg::Float32>(
          nodeInterfaces(), topic_name, 10,
          [this](const std_msgs::msg::Float32::SharedPtr msg) {
            last_pct_.store(msg->data);
          });
    }

    // 周期检测电量并记录含格式符的日志
    UpdateResult onUpdate(StateContext& ctx, Duration) override {
      ctx.logger().info("battery check %s%n safe");
      if (last_pct_.load() < 20.0f) {
        ctx.postEventIfCurrent(ctx.epoch(), Event::make("ev.low_battery"));
      }
      return UpdateResult::Running;
    }

   private:
    // 电量话题订阅器
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_;
    // 最新收到的电量百分比
    std::atomic<float> last_pct_{100.0f};
  };

  // 使用独立节点与 RosStateMachineBridge 联合验证
  rclcpp::Node::SharedPtr raw_node =
      std::make_shared<rclcpp::Node>("e2e_t3_18_sm_node");
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<BatteryWatcherState>(
          "patrol", RosNodeInterfaces(raw_node), "/e2e_t3_18_battery"))
      .addLambdaState("charging", [](LambdaState&) {})
      .setInitialState("patrol")
      .addTransition("patrol", "ev.low_battery", "charging");

  RosStateMachineBridge bridge(raw_node, builder.build());
  bridge.start();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(raw_node);
  exec.add_node(client);
  std::atomic<bool> spinning{true};
  std::thread spin_thread([&]() {
    while (spinning.load() && rclcpp::ok()) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  });

  auto pub = client->create_publisher<std_msgs::msg::Float32>(
      "/e2e_t3_18_battery", 10);
  auto st_cli = client->create_client<easy_sm_msgs::srv::GetStatus>(
      "/e2e_t3_18_sm_node/get_status");
  ASSERT_TRUE(st_cli->wait_for_service(std::chrono::seconds(3)));

  std_msgs::msg::Float32 batt_msg;
  batt_msg.data = 15.0f;
  pub->publish(batt_msg);

  std::string leaf;
  for (int i = 0; i < 50; ++i) {
    pub->publish(batt_msg);
    auto st_req = std::make_shared<easy_sm_msgs::srv::GetStatus::Request>();
    leaf = st_cli->async_send_request(st_req).get()->status.state.leaf_state;
    if (leaf == "charging") {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  EXPECT_EQ(leaf, "charging");

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

}  // 结束匿名命名空间
