#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/state_machine.hpp"
#include "easy_sm_msgs/action/execute_task.hpp"
#include "easy_sm_msgs/msg/key_value.hpp"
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
#include "example_interfaces/action/fibonacci.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros_e2e_stubs.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace {

using namespace easy_sm::core;
using namespace easy_sm::ros;
using namespace easy_sm_ros_e2e;

// 用于验证慢速动作与过期回调隔离的测试动作状态类
class EdgeActionState
    : public RosActionState<example_interfaces::action::Fibonacci> {
 public:
  // 构造边缘测试动作状态
  EdgeActionState(StateId id,
                  const RosNodeInterfaces& interfaces,
                  const std::string& action_name,
                  std::shared_ptr<std::atomic<int> > stale_hits)
      : RosActionState<example_interfaces::action::Fibonacci>(
            std::move(id), interfaces, action_name),
        stale_hits_(std::move(stale_hits)) {}

  // 构造 Fibonacci 目标
  Goal buildGoal(StateContext&) override {
    Goal goal;
    goal.order = 2;
    return goal;
  }

  // 反馈回调按执行世代防串扰投递
  void onFeedback(StateContext& ctx,
                  const std::shared_ptr<const Feedback>&) override {
    if (!ctx.postEventIfCurrent(ctx.epoch(), Event::make("ev.fb_tick"))) {
      stale_hits_->fetch_add(1);
    }
  }

  // 结果回调按执行世代防串扰投递
  void onResult(StateContext& ctx, const WrappedResult& result) override {
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
      if (!ctx.postEventIfCurrent(ctx.epoch(), Event::make("ev.act_done"))) {
        stale_hits_->fetch_add(1);
      }
    } else {
      (void)ctx.postEventIfCurrent(ctx.epoch(), Event::make("ev.act_fail"));
    }
  }

 private:
  // 统计过期回调被拦截次数的原子计数器
  std::shared_ptr<std::atomic<int> > stale_hits_;
};

// 用于验证延迟服务响应隔离与超时的测试服务状态类
class EdgeServiceState : public RosServiceState<std_srvs::srv::SetBool> {
 public:
  // 构造边缘测试服务状态
  EdgeServiceState(StateId id,
                   const RosNodeInterfaces& interfaces,
                   const std::string& service_name,
                   std::shared_ptr<std::atomic<int> > late_ignored)
      : RosServiceState<std_srvs::srv::SetBool>(std::move(id), interfaces,
                                                service_name),
        late_ignored_(std::move(late_ignored)) {}

  // 构造服务请求
  std::shared_ptr<Request> buildRequest(StateContext&) override {
    std::shared_ptr<Request> req = std::make_shared<Request>();
    req->data = true;
    return req;
  }

  // 服务响应按执行世代投递完成事件
  void onResponse(StateContext& ctx,
                  const std::shared_ptr<Response>&) override {
    if (!ctx.postEventIfCurrent(ctx.epoch(), Event::make("ev.svc_done"))) {
      late_ignored_->fetch_add(1);
    }
  }

 private:
  // 统计过期服务响应被忽略次数的原子计数器
  std::shared_ptr<std::atomic<int> > late_ignored_;
};

// 验证向 RosNodeInterfaces 传入空节点指针安全抛异常不段错误（用例 T2-F12-01）
TEST(Tier2_F12_RosAdapters, T2_F12_01_NullNodePointerHandling) {
  // 空普通节点共享指针
  rclcpp::Node::SharedPtr null_node;
  // 空生命周期节点共享指针
  rclcpp_lifecycle::LifecycleNode::SharedPtr null_lc;
  EXPECT_THROW((void)RosNodeInterfaces(null_node), std::invalid_argument);
  EXPECT_THROW((void)RosNodeInterfaces(null_lc), std::invalid_argument);
}

// 验证 use_sim_time=true 但缺失 /clock 时返回零时间不崩溃（用例 T2-F12-02）
TEST(Tier2_F12_RosAdapters, T2_F12_02_MissingClockReturnsZeroCleanly) {
  // 启用仿真时钟但无 /clock 发布者
  rclcpp::NodeOptions opts;
  opts.append_parameter_override("use_sim_time", true);
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t2_f12_02_node", opts);
  // ROS 时钟适配器实例
  std::shared_ptr<RosClock> clk = std::make_shared<RosClock>(node);

  // 读取时钟并检查状态机驻留时长
  const TimePoint now_tp = clk->now();
  EXPECT_EQ(now_tp.time_since_epoch().count(), 0);

  StateMachineOptions sm_opts;
  sm_opts.clock = clk;
  StateMachineBuilder builder(sm_opts);
  builder.addLambdaState("idle", [](LambdaState&) {}).setInitialState("idle");
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(sm->timeInState(), Duration::zero());
}

// 验证 /clock 向后回跳时状态机不发生无符号下溢或误触发超时（用例 T2-F12-03）
TEST(Tier2_F12_RosAdapters, T2_F12_03_BackwardClockJumpSafe) {
  // 启用仿真时钟的节点
  rclcpp::NodeOptions opts;
  opts.append_parameter_override("use_sim_time", true);
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t2_f12_03_node", opts);
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub =
      node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);

  // 配置 5 秒状态超时
  StateConfig cfg;
  cfg.timeout = std::chrono::seconds(5);
  StateMachineOptions sm_opts;
  sm_opts.clock = std::make_shared<RosClock>(node);

  StateMachineBuilder builder(sm_opts);
  builder.addLambdaState("wait", [](LambdaState&) {}, builtin::kRootStateId, cfg)
      .addLambdaState("timed_out", [](LambdaState&) {})
      .setInitialState("wait")
      .onTimeout("wait", "timed_out");
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);

  // 先推进至 50s 后启动状态机，再回跳至 10s
  publishSimClock(clock_pub, 50, 0);
  for (int i = 0; i < 5; ++i) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  publishSimClock(clock_pub, 10, 0);
  for (int i = 0; i < 5; ++i) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "wait");
  EXPECT_GE(sm->timeInState().count(), 0);
}

// 验证 RosLogger 安全处理空字符串、格式符与超长文本（用例 T2-F12-05）
TEST(Tier2_F12_RosAdapters, T2_F12_05_RosLoggerFormatStringSafety) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t2_f12_05_node");
  // ROS 日志适配器实例
  RosLogger logger(node->get_logger());
  const std::string large_msg(2048, 'R');
  EXPECT_NO_THROW({
    logger.info("");
    logger.warn("%s%n%x");
    logger.error(large_msg);
  });
}

// 验证 RosActionState 抢占切换后延迟到达的旧世代反馈和结果被隔离丢弃（用例 T2-F13-01）
TEST(Tier2_F13_RosActionServiceStates, T2_F13_01_ActionStaleEpochDelayedResult) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t2_f13_01_node");
  StubFibonacciServer stub(node, "t2_f13_01_fib");
  stub.delay_ms.store(250);
  std::shared_ptr<std::atomic<int> > stale_hits =
      std::make_shared<std::atomic<int> >(0);

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<EdgeActionState>(
          "act", RosNodeInterfaces(node), "t2_f13_01_fib", stale_hits))
      .addLambdaState("B", [](LambdaState&) {})
      .addLambdaState("bad_done", [](LambdaState&) {})
      .setInitialState("act")
      .addTransition("act", "ev.act_done", "bad_done")
      .addTransition("B", "ev.act_done", "bad_done");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int i = 0; i < 20 && stub.received_goals.load() == 0; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(sm->switchTask("B", PreemptPolicy::ForceImmediate), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "B");

  // 等待旧动作响应到达并确认状态仍停留在 B
  for (int i = 0; i < 30; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(sm->currentLeafState(), "B");
}

// 验证 RosServiceState 抢占切换后延迟服务响应被过期世代丢弃（用例 T2-F13-02）
TEST(Tier2_F13_RosActionServiceStates, T2_F13_02_ServiceStaleEpochDelayedResponse) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t2_f13_02_node");
  StubSetBoolServer stub(node, "t2_f13_02_srv");
  stub.response_delay_ms.store(250);
  std::shared_ptr<std::atomic<int> > late_ignored =
      std::make_shared<std::atomic<int> >(0);

  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<EdgeServiceState>(
          "svc", RosNodeInterfaces(node), "t2_f13_02_srv", late_ignored))
      .addLambdaState("B", [](LambdaState&) {})
      .addLambdaState("bad_done", [](LambdaState&) {})
      .setInitialState("svc")
      .addTransition("svc", "ev.svc_done", "bad_done")
      .addTransition("B", "ev.svc_done", "bad_done");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int i = 0; i < 20 && stub.request_count.load() == 0; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(sm->switchTask("B", PreemptPolicy::ForceImmediate), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "B");

  for (int i = 0; i < 30; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(sm->currentLeafState(), "B");
}

// 验证 RosServiceState 超时清理挂起请求且延迟响应无崩溃或泄漏（用例 T2-F13-03）
TEST(Tier2_F13_RosActionServiceStates, T2_F13_03_ServiceTimeoutAndRemovePending) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t2_f13_03_node");
  StubSetBoolServer stub(node, "t2_f13_03_srv");
  stub.response_delay_ms.store(450);
  std::shared_ptr<std::atomic<int> > late_ignored =
      std::make_shared<std::atomic<int> >(0);

  // 配置 150ms 状态超时
  StateConfig svc_cfg;
  svc_cfg.timeout = std::chrono::milliseconds(150);

  StateMachineBuilder builder;
  builder
      .addState(
          std::make_shared<EdgeServiceState>("svc", RosNodeInterfaces(node),
                                             "t2_f13_03_srv", late_ignored),
          builtin::kRootStateId, svc_cfg)
      .addLambdaState("timeout_ok", [](LambdaState&) {})
      .setInitialState("svc")
      .onTimeout("svc", "timeout_ok");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int i = 0; i < 30 && sm->currentLeafState() != "timeout_ok"; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(sm->currentLeafState(), "timeout_ok");

  // 等待服务端延迟回复到达
  for (int i = 0; i < 40; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(sm->currentLeafState(), "timeout_ok");
}

// 验证服务端不可用时 RosActionState 与 RosServiceState 不阻塞死锁（用例 T2-F13-04）
TEST(Tier2_F13_RosActionServiceStates, T2_F13_04_UnavailableServerNoBlock) {
  // 测试节点实例（故意不启动任何服务端）
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t2_f13_04_node");
  std::shared_ptr<std::atomic<int> > dummy =
      std::make_shared<std::atomic<int> >(0);

  // 动作与服务状态配置短超时回退
  StateConfig cfg;
  cfg.timeout = std::chrono::milliseconds(200);

  StateMachineBuilder builder;
  builder
      .addState(
          std::make_shared<EdgeActionState>("act", RosNodeInterfaces(node),
                                            "missing_act", dummy),
          builtin::kRootStateId, cfg)
      .addState(
          std::make_shared<EdgeServiceState>("svc", RosNodeInterfaces(node),
                                             "missing_srv", dummy),
          builtin::kRootStateId, cfg)
      .addLambdaState("fallback", [](LambdaState&) {})
      .setInitialState("act")
      .onTimeout("act", "svc")
      .addTransition("act", "ev.act_fail", "svc")
      .onTimeout("svc", "fallback")
      .addTransition("svc", "ev.svc_done", "fallback");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int i = 0; i < 60 && sm->currentLeafState() != "fallback"; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(sm->currentLeafState(), "fallback");
}

// 验证动作服务端无视取消请求时按 preempt_timeout 兜底退出抢占（用例 T2-F13-05）
TEST(Tier2_F13_RosActionServiceStates, T2_F13_05_UnresponsiveCancelPreemptTimeout) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t2_f13_05_node");
  StubNavigateToPoseServer nav_stub(node, "t2_f13_05_nav");
  nav_stub.ignore_cancel.store(true);
  nav_stub.exec_delay_ms.store(1000);

  // 定义简单的 Nav2 动作测试状态
  class NavTestState : public RosActionState<nav2_msgs::action::NavigateToPose> {
   public:
    // 构造 Nav2 测试状态
    NavTestState(StateId id,
                 const RosNodeInterfaces& interfaces,
                 const std::string& name)
        : RosActionState<nav2_msgs::action::NavigateToPose>(
              std::move(id), interfaces, name) {}
    // 构造导航目标
    Goal buildGoal(StateContext&) override { return Goal(); }
  };

  // 配置 100ms 异步抢占超时
  StateConfig cfg;
  cfg.preempt_timeout = std::chrono::milliseconds(100);

  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<NavTestState>("nav", RosNodeInterfaces(node),
                                               "t2_f13_05_nav"),
                builtin::kRootStateId, cfg)
      .addLambdaState("safe", [](LambdaState&) {})
      .setInitialState("nav");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int i = 0; i < 25 && nav_stub.received_goals.load() == 0; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  std::future<ErrorCode> fut =
      sm->switchTaskAsync("safe", PreemptPolicy::Graceful);
  for (int i = 0; i < 40 && sm->currentLeafState() != "safe"; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(fut.get(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "safe");
}

// 验证 ~/post_event 与 ~/switch_task 越界 IDL 枚举值被安全拒绝（用例 T2-F14-01）
TEST(Tier2_F14_RosBridge, T2_F14_01_OutOfRangeIdlEnumsRejected) {
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("t2_f14_01_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("t2_f14_01_client");

  StateMachineBuilder builder;
  builder.addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A");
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

  auto post_cli = client->create_client<easy_sm_msgs::srv::PostEvent>(
      "/t2_f14_01_host/post_event");
  auto sw_cli = client->create_client<easy_sm_msgs::srv::SwitchTask>(
      "/t2_f14_01_host/switch_task");
  ASSERT_TRUE(post_cli->wait_for_service(std::chrono::seconds(3)));
  ASSERT_TRUE(sw_cli->wait_for_service(std::chrono::seconds(3)));

  auto post_req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
  post_req->event_id = "e";
  post_req->priority = 255u;
  auto post_resp = post_cli->async_send_request(post_req).get();
  EXPECT_FALSE(post_resp->accepted);
  EXPECT_NE(post_resp->error_code, 0);
  EXPECT_FALSE(post_resp->message.empty());

  auto sw_req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
  sw_req->target_state = "B";
  sw_req->preempt_policy = 99u;
  auto sw_resp = sw_cli->async_send_request(sw_req).get();
  EXPECT_FALSE(sw_resp->accepted);
  EXPECT_NE(sw_resp->error_code, 0);
  EXPECT_FALSE(sw_resp->message.empty());

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

// 验证无效 KeyValue.type_hint 与非法数值字符串被安全拒绝不抛崩溃（用例 T2-F14-02）
TEST(Tier2_F14_RosBridge, T2_F14_02_InvalidKeyValueParamsRejected) {
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("t2_f14_02_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("t2_f14_02_client");

  StateMachineBuilder builder;
  builder.addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A")
      .addTransition("A", "ev", "B");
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

  auto post_cli = client->create_client<easy_sm_msgs::srv::PostEvent>(
      "/t2_f14_02_host/post_event");
  auto sw_cli = client->create_client<easy_sm_msgs::srv::SwitchTask>(
      "/t2_f14_02_host/switch_task");
  ASSERT_TRUE(post_cli->wait_for_service(std::chrono::seconds(3)));
  ASSERT_TRUE(sw_cli->wait_for_service(std::chrono::seconds(3)));

  // 非法整数格式
  {
    auto req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
    req->event_id = "ev";
    req->priority = 1;
    easy_sm_msgs::msg::KeyValue kv;
    kv.key = "x";
    kv.value = "abc";
    kv.type_hint = "int";
    req->params.push_back(kv);
    auto resp = post_cli->async_send_request(req).get();
    EXPECT_FALSE(resp->accepted);
    EXPECT_NE(resp->error_code, 0);
  }
  // 非法布尔格式
  {
    auto req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
    req->target_state = "B";
    req->preempt_policy = 1;
    easy_sm_msgs::msg::KeyValue kv;
    kv.key = "y";
    kv.value = "maybe";
    kv.type_hint = "bool";
    req->params.push_back(kv);
    auto resp = sw_cli->async_send_request(req).get();
    EXPECT_FALSE(resp->accepted);
    EXPECT_NE(resp->error_code, 0);
  }
  // 未知 type_hint
  {
    auto req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
    req->event_id = "ev";
    req->priority = 1;
    easy_sm_msgs::msg::KeyValue kv;
    kv.key = "z";
    kv.value = "1";
    kv.type_hint = "bad_hint";
    req->params.push_back(kv);
    auto resp = post_cli->async_send_request(req).get();
    EXPECT_FALSE(resp->accepted);
    EXPECT_NE(resp->error_code, 0);
  }

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

// 验证 ~/execute_task 负超时、超时失败以及客户端取消目标（用例 T2-F14-03）
TEST(Tier2_F14_RosBridge, T2_F14_03_ExecuteTaskTimeoutAndCancel) {
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("t2_f14_03_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("t2_f14_03_client");

  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("slow",
                      [](LambdaState& s) {
                        s.onUpdate([](StateContext&, Duration) {
                          return UpdateResult::Running;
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

  auto act_cli =
      rclcpp_action::create_client<easy_sm_msgs::action::ExecuteTask>(
          client, "/t2_f14_03_host/execute_task");
  ASSERT_TRUE(act_cli->wait_for_action_server(std::chrono::seconds(3)));

  // 短超时触发 Timeout 结果
  {
    easy_sm_msgs::action::ExecuteTask::Goal goal;
    goal.target_state = "slow";
    goal.timeout_sec = 0.12f;
    auto gh = act_cli->async_send_goal(goal).get();
    ASSERT_NE(gh, nullptr);
    auto res = act_cli->async_get_result(gh).get();
    EXPECT_FALSE(res.result->success);
    EXPECT_EQ(res.result->error_code, static_cast<int32_t>(ErrorCode::Timeout));
  }

  // 客户端中途取消目标
  {
    easy_sm_msgs::action::ExecuteTask::Goal goal;
    goal.target_state = "slow";
    goal.timeout_sec = 5.0f;
    auto gh = act_cli->async_send_goal(goal).get();
    ASSERT_NE(gh, nullptr);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    auto cancel_fut = act_cli->async_cancel_goal(gh);
    ASSERT_EQ(cancel_fut.wait_for(std::chrono::seconds(3)),
              std::future_status::ready);
    auto res = act_cli->async_get_result(gh).get();
    EXPECT_FALSE(res.result->success);
  }

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

// 验证 ~/list_states 无效格式与 ~/get_status(include_blackboard=false)（用例 T2-F14-04）
TEST(Tier2_F14_RosBridge, T2_F14_04_ListStatesInvalidFormatAndGetStatusNoBb) {
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("t2_f14_04_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("t2_f14_04_client");

  StateMachineBuilder builder;
  builder.addLambdaState("A", [](LambdaState&) {}).setInitialState("A");
  auto sm = builder.build();
  sm->blackboard()->set<int>("secret", 123);
  RosStateMachineBridge bridge(host, std::move(sm));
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
      "/t2_f14_04_host/list_states");
  auto st_cli = client->create_client<easy_sm_msgs::srv::GetStatus>(
      "/t2_f14_04_host/get_status");
  ASSERT_TRUE(ls_cli->wait_for_service(std::chrono::seconds(3)));
  ASSERT_TRUE(st_cli->wait_for_service(std::chrono::seconds(3)));

  auto ls_req = std::make_shared<easy_sm_msgs::srv::ListStates::Request>();
  ls_req->graph_format = "xml";
  auto ls_resp = ls_cli->async_send_request(ls_req).get();
  EXPECT_EQ(ls_resp->states.size(), 1u);

  auto st_req = std::make_shared<easy_sm_msgs::srv::GetStatus::Request>();
  st_req->include_blackboard = false;
  auto st_resp = st_cli->async_send_request(st_req).get();
  EXPECT_TRUE(st_resp->blackboard_summary.empty());

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

// 验证桥接器未激活拒绝调用及 AsyncCleanup 期间同步 SwitchTask 无死锁（用例 T2-F14-05）
TEST(Tier2_F14_RosBridge, T2_F14_05_InactiveRejectionAndCallbackGroupNoDeadlock) {
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("t2_f14_05_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("t2_f14_05_client");

  // 需要 2 步异步清理的状态 A
  class TwoTickCleanupState : public StateBase {
   public:
    // 构造 2 步清理状态
    explicit TwoTickCleanupState(StateId id) : StateBase(std::move(id)) {}
    // 重置清理计数
    void onEnter(StateContext&) override { ticks_ = 0; }
    // 请求异步清理
    PreemptAck onPreemptRequested(StateContext&, const std::string&) override {
      return PreemptAck::AsyncCleanup;
    }
    // 两步后完成清理
    PreemptCleanupStatus onPreemptUpdate(StateContext&, Duration) override {
      ++ticks_;
      return ticks_ >= 2 ? PreemptCleanupStatus::CleanedUp
                         : PreemptCleanupStatus::InProgress;
    }

   private:
    // 已执行清理步数
    int ticks_{0};
  };

  StateMachineBuilder builder;
  builder.addState(std::make_shared<TwoTickCleanupState>("A"))
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A");

  RosStateMachineBridge bridge(host, builder.build());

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

  auto post_cli = client->create_client<easy_sm_msgs::srv::PostEvent>(
      "/t2_f14_05_host/post_event");
  auto sw_cli = client->create_client<easy_sm_msgs::srv::SwitchTask>(
      "/t2_f14_05_host/switch_task");
  ASSERT_TRUE(post_cli->wait_for_service(std::chrono::seconds(3)));
  ASSERT_TRUE(sw_cli->wait_for_service(std::chrono::seconds(3)));

  // 未 start() 时应返回 NotStarted
  auto post_req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
  post_req->event_id = "ev";
  post_req->priority = 1;
  auto post_resp = post_cli->async_send_request(post_req).get();
  EXPECT_FALSE(post_resp->accepted);
  EXPECT_EQ(post_resp->error_code,
            static_cast<int32_t>(ErrorCode::NotStarted));

  // 启动后同步调用 SwitchTask 到 B 应借助独立 CallbackGroup 驱动 tick 完成而不死锁
  bridge.start();
  auto sw_req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
  sw_req->target_state = "B";
  sw_req->preempt_policy =
      easy_sm_msgs::srv::SwitchTask::Request::PREEMPT_GRACEFUL;
  auto sw_fut = sw_cli->async_send_request(sw_req);
  ASSERT_EQ(sw_fut.wait_for(std::chrono::seconds(3)),
            std::future_status::ready);
  auto sw_resp = sw_fut.get();
  EXPECT_TRUE(sw_resp->accepted);
  EXPECT_EQ(sw_resp->error_code, 0);

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

}  // 结束匿名命名空间
