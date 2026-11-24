#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>

#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/state_machine.hpp"
#include "easy_sm_ros/ros_action_state.hpp"
#include "easy_sm_ros/ros_node_interfaces.hpp"
#include "easy_sm_ros/ros_service_state.hpp"
#include "example_interfaces/action/fibonacci.hpp"
#include "example_interfaces/srv/set_bool.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros_test_helpers.hpp"

namespace {

using namespace easy_sm::core;
using namespace easy_sm::ros;
using namespace easy_sm_ros_test;

// 注册全局 ROS 2 测试环境实例
::testing::Environment* const g_ros_env =
    ::testing::AddGlobalTestEnvironment(new RosGlobalEnv());

// 封装 Fibonacci Action 的测试状态类，统计反馈与过期世代拦截次数
class FibTestActionState
    : public RosActionState<example_interfaces::action::Fibonacci> {
 public:
  // 构造 Fibonacci 测试动作状态
  FibTestActionState(StateId id,
                     RosNodeInterfaces interfaces,
                     const std::string& action_name)
      : RosActionState<example_interfaces::action::Fibonacci>(
            std::move(id), std::move(interfaces), action_name) {}

  // 构造目标请求消息
  Goal buildGoal(StateContext&) override {
    // 构造计算 3 阶斐波那契数的目标
    Goal goal;
    goal.order = 3;
    return goal;
  }

  // 接收并累计动作反馈次数，同时校验事件投递隔离
  void onFeedback(StateContext& ctx,
                  const std::shared_ptr<const Feedback>&) override {
    feedback_count.fetch_add(1);
    if (!ctx.postEventIfCurrent(ctx.epoch(), Event::make("ev.fb_ping"))) {
      stale_dropped.fetch_add(1);
    }
  }

  // 收到结果后使用基类默认实现投递 kEventStateSucceeded 或 kEventStateFailed
  void onResult(StateContext& ctx, const WrappedResult& result) override {
    result_count.fetch_add(1);
    RosActionState<example_interfaces::action::Fibonacci>::onResult(ctx,
                                                                    result);
  }

  // 收到的反馈回调总次数
  std::atomic<int> feedback_count{0};

  // 收到的结果回调总次数
  std::atomic<int> result_count{0};

  // 过期世代被拦截次数
  std::atomic<int> stale_dropped{0};
};

// 封装 SetBool Service 的测试状态类
class SetBoolTestServiceState
    : public RosServiceState<example_interfaces::srv::SetBool> {
 public:
  // 构造 SetBool 测试服务状态
  SetBoolTestServiceState(StateId id,
                          RosNodeInterfaces interfaces,
                          const std::string& service_name,
                          Duration req_timeout = Duration::zero())  // 请求超时时间
      : RosServiceState<example_interfaces::srv::SetBool>(
            std::move(id), std::move(interfaces), service_name, req_timeout) {}

  // 构造 SetBool 服务请求消息
  SharedRequest buildRequest(StateContext&) override {
    // 构造布尔值为 true 的请求对象
    SharedRequest req = std::make_shared<Request>();
    req->data = true;
    return req;
  }

  // 记录响应并触发完成事件
  void onResponse(StateContext& ctx, const SharedResponse& response) override {
    response_count.fetch_add(1);
    if (response && response->success) {
      (void)ctx.postEventIfCurrent(ctx.epoch(),
                                   builtin::kEventStateSucceeded);
    } else {
      (void)ctx.postEventIfCurrent(ctx.epoch(), builtin::kEventStateFailed);
    }
  }

  // 记录内部超时触发次数
  void onTimeout(StateContext& ctx) override {
    timeout_count.fetch_add(1);
    RosServiceState<example_interfaces::srv::SetBool>::onTimeout(ctx);
  }

  // 收到服务响应次数计数
  std::atomic<int> response_count{0};

  // 内部请求超时次数计数
  std::atomic<int> timeout_count{0};
};

// 验证 RosActionState 正常接收多个反馈并按 Succeeded 触发 onDone 转移
TEST(RosActionServiceTest, ActionStateGoalFeedbackAndSucceeded) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("act_ok_node"));
  // 唯一动作名称
  const std::string act_name = "/" + uniqueName("fib_ok");
  // 启动可控动作桩服务端
  StubFibonacciServer stub(node, act_name);

  // 创建动作状态共享指针
  std::shared_ptr<FibTestActionState> act_state =
      std::make_shared<FibTestActionState>("act", RosNodeInterfaces(node),
                                           act_name);

  // 装配状态机
  StateMachineBuilder builder;
  builder.addState(act_state)
      .addLambdaState("done", [](LambdaState&) {})
      .addLambdaState("failed", [](LambdaState&) {})
      .setInitialState("act")
      .onDone("act", "done")
      .onFail("act", "failed");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_TRUE(waitForCondition(
      [&]() { return sm->currentLeafState() == "done"; },
      std::chrono::milliseconds(3000),
      [&]() {
        rclcpp::spin_some(node);
        (void)sm->tick();
      }));
  EXPECT_GE(act_state->feedback_count.load(), 2);
  EXPECT_EQ(act_state->result_count.load(), 1);
  EXPECT_FALSE(act_state->hasActiveGoal());
}

// 验证 RosActionState 目标被服务端中止时触发 onFail 转移
TEST(RosActionServiceTest, ActionStateAbortedTriggersOnFail) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("act_abort_node"));
  // 唯一动作名称
  const std::string act_name = "/" + uniqueName("fib_abort");
  // 配置为立即 ABORTED 的动作桩服务端
  StubFibonacciServer stub(node, act_name);
  stub.abort_goals.store(true);

  // 装配状态机
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<FibTestActionState>(
          "act", RosNodeInterfaces(node), act_name))
      .addLambdaState("done", [](LambdaState&) {})
      .addLambdaState("failed", [](LambdaState&) {})
      .setInitialState("act")
      .onDone("act", "done")
      .onFail("act", "failed");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_TRUE(waitForCondition(
      [&]() { return sm->currentLeafState() == "failed"; },
      std::chrono::milliseconds(3000),
      [&]() {
        rclcpp::spin_some(node);
        (void)sm->tick();
      }));
}

// 验证 RosActionState 在 Graceful 切换时协作式发送 async_cancel_goal 完成退出
TEST(RosActionServiceTest, ActionStateCooperativeCancelOnGracefulSwitch) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("act_cancel_node"));
  // 唯一动作名称
  const std::string act_name = "/" + uniqueName("fib_cancel");
  // 配置慢速动作桩服务端
  StubFibonacciServer stub(node, act_name);
  stub.step_delay_ms.store(250);

  // 装配状态机
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<FibTestActionState>(
          "act", RosNodeInterfaces(node), act_name))
      .addLambdaState("idle", [](LambdaState&) {})
      .setInitialState("act");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_TRUE(waitForCondition(
      [&]() { return stub.received_goals.load() >= 1; },
      std::chrono::milliseconds(3000),
      [&]() {
        rclcpp::spin_some(node);
        (void)sm->tick();
      }));

  // 发起优雅切换任务请求，验证触发 AsyncCleanup 与协作取消
  std::future<ErrorCode> sw_fut =
      sm->switchTaskAsync("idle", PreemptPolicy::Graceful);
  ASSERT_TRUE(waitForCondition(
      [&]() { return sm->currentLeafState() == "idle"; },
      std::chrono::milliseconds(3000),
      [&]() {
        rclcpp::spin_some(node);
        (void)sm->tick();
      }));
  EXPECT_EQ(sw_fut.get(), ErrorCode::Ok);
  EXPECT_GE(stub.received_cancels.load(), 1);
}

// 验证 RosActionState 服务端不可用时非阻塞返回并投递失败事件
TEST(RosActionServiceTest, ActionStateUnavailableServerNonBlocking) {
  // 测试节点实例（不启动动作服务端）
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("act_missing_node"));

  // 装配状态机
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<FibTestActionState>(
          "act", RosNodeInterfaces(node), "/" + uniqueName("missing_fib")))
      .addLambdaState("fallback", [](LambdaState&) {})
      .setInitialState("act")
      .onFail("act", "fallback");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);

  // 启动起始时间点
  const std::chrono::steady_clock::time_point t0 =
      std::chrono::steady_clock::now();
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  // 消费失败事件完成转移
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  // 启动与调度耗时
  const std::chrono::milliseconds elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - t0);
  EXPECT_LT(elapsed.count(), 100);
  EXPECT_EQ(sm->currentLeafState(), "fallback");
}

// 验证 RosActionState 取消被拒绝时由 preempt_timeout 兜底强退
TEST(RosActionServiceTest, ActionStateUnresponsiveCancelHitsPreemptTimeout) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("act_preempt_to_node"));
  // 唯一动作名称
  const std::string act_name = "/" + uniqueName("fib_ignore_cancel");
  // 桩服务端拒绝取消并挂起直到手动放行
  StubFibonacciServer stub(node, act_name);
  stub.ignore_cancel.store(true);
  stub.hold_until_released.store(true);

  // 配置 120ms 异步抢占清理超时上限
  StateConfig act_cfg;
  act_cfg.preempt_timeout = std::chrono::milliseconds(120);

  // 装配状态机
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<FibTestActionState>(
                    "act", RosNodeInterfaces(node), act_name),
                builtin::kRootStateId, act_cfg)
      .addLambdaState("safe", [](LambdaState&) {})
      .setInitialState("act");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_TRUE(waitForCondition(
      [&]() { return stub.received_goals.load() >= 1; },
      std::chrono::milliseconds(3000),
      [&]() {
        rclcpp::spin_some(node);
        (void)sm->tick();
      }));

  // 发起 Graceful 切换，应受 preempt_timeout 兜底切换到 safe
  std::future<ErrorCode> sw_fut =
      sm->switchTaskAsync("safe", PreemptPolicy::Graceful);
  ASSERT_TRUE(waitForCondition(
      [&]() { return sm->currentLeafState() == "safe"; },
      std::chrono::milliseconds(3000),
      [&]() {
        rclcpp::spin_some(node);
        (void)sm->tick();
      }));
  EXPECT_EQ(sw_fut.get(), ErrorCode::Ok);
  stub.release();
}

// 验证强切退出 RosActionState 后延迟到达的旧世代反馈与成功结果被彻底隔离
TEST(RosActionServiceTest, ActionStateStaleEpochDelayedFeedbackAndResultIsolation) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("act_stale_node"));
  // 唯一动作名称
  const std::string act_name = "/" + uniqueName("fib_stale");
  // 桩服务端挂起响应，待强切后再确定性放行
  StubFibonacciServer stub(node, act_name);
  stub.ignore_cancel.store(true);
  stub.hold_until_released.store(true);

  // 创建动作状态共享指针
  std::shared_ptr<FibTestActionState> act_state =
      std::make_shared<FibTestActionState>("act", RosNodeInterfaces(node),
                                           act_name);

  // 为 other 状态同时挂上反馈事件与 onDone 转移，确保若发生串扰必会误入 corrupted
  StateMachineBuilder builder;
  builder.addState(act_state)
      .addLambdaState("other", [](LambdaState&) {})
      .addLambdaState("corrupted", [](LambdaState&) {})
      .setInitialState("act")
      .onDone("act", "corrupted")
      .onDone("other", "corrupted")
      .addTransition("other", "ev.fb_ping", "corrupted");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_TRUE(waitForCondition(
      [&]() { return stub.received_goals.load() >= 1; },
      std::chrono::milliseconds(3000),
      [&]() {
        rclcpp::spin_some(node);
        (void)sm->tick();
      }));

  // 立即强切离开 act 状态
  ASSERT_EQ(sm->switchTask("other", PreemptPolicy::ForceImmediate),
            ErrorCode::Ok);
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  ASSERT_EQ(sm->currentLeafState(), "other");

  // 放行旧目标，让其向客户端发送延迟反馈与 SUCCEEDED 结果
  stub.release();
  for (int i = 0; i < 20; ++i) {
    rclcpp::spin_some(node);
    (void)sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(sm->currentLeafState(), "other");
  EXPECT_EQ(act_state->result_count.load(), 0);
}

// 验证 RosServiceState 异步发送服务请求并在收到响应后正常流转
TEST(RosActionServiceTest, ServiceStateAsyncRequestResponseTransition) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("svc_ok_node"));
  // 唯一服务名称
  const std::string srv_name = "/" + uniqueName("set_bool_ok");
  // 创建服务测试桩服务端
  StubSetBoolServer stub(node, srv_name);

  // 装配状态机
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<SetBoolTestServiceState>(
          "svc", RosNodeInterfaces(node), srv_name))
      .addLambdaState("done", [](LambdaState&) {})
      .addLambdaState("failed", [](LambdaState&) {})
      .setInitialState("svc")
      .onDone("svc", "done")
      .onFail("svc", "failed");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_TRUE(waitForCondition(
      [&]() { return sm->currentLeafState() == "done"; },
      std::chrono::milliseconds(3000),
      [&]() {
        rclcpp::spin_some(node);
        (void)sm->tick();
      }));
  EXPECT_GE(stub.request_count.load(), 1);
}

// 验证强切离开 RosServiceState 后延迟到达的旧世代服务响应被丢弃
TEST(RosActionServiceTest, ServiceStateStaleEpochDelayedResponseIsolation) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("svc_stale_node"));
  // 唯一服务名称
  const std::string srv_name = "/" + uniqueName("set_bool_stale");
  // 桩服务端挂起回复直至强切完成
  StubSetBoolServer stub(node, srv_name);
  stub.hold_until_released.store(true);

  // 服务状态共享指针
  std::shared_ptr<SetBoolTestServiceState> svc_state =
      std::make_shared<SetBoolTestServiceState>("svc", RosNodeInterfaces(node),
                                                srv_name);

  // 装配状态机
  StateMachineBuilder builder;
  builder.addState(svc_state)
      .addLambdaState("other", [](LambdaState&) {})
      .addLambdaState("corrupted", [](LambdaState&) {})
      .setInitialState("svc")
      .onDone("svc", "corrupted")
      .onDone("other", "corrupted");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_TRUE(waitForCondition(
      [&]() { return stub.request_count.load() >= 1; },
      std::chrono::milliseconds(3000),
      [&]() {
        rclcpp::spin_some(node);
        (void)sm->tick();
      }));

  // 强切至 other 使旧世代失效，并释放挂起响应
  ASSERT_EQ(sm->switchTask("other", PreemptPolicy::ForceImmediate),
            ErrorCode::Ok);
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  ASSERT_EQ(sm->currentLeafState(), "other");
  EXPECT_FALSE(svc_state->hasPendingRequest());

  stub.release();
  for (int i = 0; i < 20; ++i) {
    rclcpp::spin_some(node);
    (void)sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(sm->currentLeafState(), "other");
  EXPECT_EQ(svc_state->response_count.load(), 0);
}

// 验证 RosServiceState 超时后调用 remove_pending_request 清理挂起请求且重复执行无泄漏
TEST(RosActionServiceTest, ServiceStateTimeoutRemovesPendingRequestNoLeak) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("svc_timeout_node"));
  // 唯一服务名称
  const std::string srv_name = "/" + uniqueName("set_bool_to");
  // 桩服务端每次挂起直到测试放行
  StubSetBoolServer stub(node, srv_name);
  stub.hold_until_released.store(true);

  // 服务状态内部请求超时 80ms
  std::shared_ptr<SetBoolTestServiceState> svc_state =
      std::make_shared<SetBoolTestServiceState>(
          "svc", RosNodeInterfaces(node), srv_name,
          std::chrono::milliseconds(80));

  // 装配多轮重试状态机
  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addState(svc_state)
      .addLambdaState("timeout_ok", [](LambdaState&) {})
      .setInitialState("idle")
      .addTransition("idle", "ev.call", "svc")
      .onFail("svc", "timeout_ok")
      .addTransition("timeout_ok", "ev.reset", "idle");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int cycle = 0; cycle < 3; ++cycle) {
    stub.resetReleaseGate();
    ASSERT_EQ(sm->postEvent("ev.call"), ErrorCode::Ok);
    ASSERT_TRUE(waitForCondition(
        [&]() { return sm->currentLeafState() == "timeout_ok"; },
        std::chrono::milliseconds(3000),
        [&]() {
          rclcpp::spin_some(node);
          (void)sm->tick();
        }));
    EXPECT_FALSE(svc_state->hasPendingRequest());
    stub.release();
    for (int i = 0; i < 8; ++i) {
      rclcpp::spin_some(node);
      (void)sm->tick();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_EQ(sm->postEvent("ev.reset"), ErrorCode::Ok);
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    ASSERT_EQ(sm->currentLeafState(), "idle");
  }
  EXPECT_EQ(svc_state->timeout_count.load(), 3);
  EXPECT_EQ(svc_state->response_count.load(), 0);
}

// 验证 RosServiceState 服务端不可用时非阻塞失败转移
TEST(RosActionServiceTest, ServiceStateUnavailableServerNonBlocking) {
  // 测试节点实例（故意不启动服务）
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("svc_missing_node"));

  // 装配状态机
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<SetBoolTestServiceState>(
          "svc", RosNodeInterfaces(node), "/" + uniqueName("missing_srv")))
      .addLambdaState("fallback", [](LambdaState&) {})
      .setInitialState("svc")
      .onFail("svc", "fallback");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "fallback");
}

// 验证 RosActionState 与 RosServiceState 兼容挂载在 LifecycleNode 上
TEST(RosActionServiceTest, ActionAndServiceStatesLifecycleNodeCompatibility) {
  // 生命周期宿主节点
  rclcpp_lifecycle::LifecycleNode::SharedPtr lc_node =
      std::make_shared<rclcpp_lifecycle::LifecycleNode>(
          uniqueName("lc_states_host"));
  // 运行测试桩服务端的普通节点
  rclcpp::Node::SharedPtr srv_node =
      std::make_shared<rclcpp::Node>(uniqueName("lc_states_srv"));

  // 唯一动作与服务名称
  const std::string act_name = "/" + uniqueName("lc_fib");
  // 唯一服务名称
  const std::string srv_name = "/" + uniqueName("lc_bool");
  // 启动桩服务端
  StubFibonacciServer fib_stub(srv_node, act_name);
  // 启动布尔服务桩服务端
  StubSetBoolServer bool_stub(srv_node, srv_name);

  // 基于 LifecycleNode 构造节点接口集合
  RosNodeInterfaces lc_ifaces(lc_node);
  // 装配串联动作与服务的状态机
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<FibTestActionState>("act", lc_ifaces,
                                                     act_name))
      .addState(std::make_shared<SetBoolTestServiceState>("svc", lc_ifaces,
                                                          srv_name))
      .addLambdaState("done", [](LambdaState&) {})
      .setInitialState("act")
      .onDone("act", "svc")
      .onDone("svc", "done");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_TRUE(waitForCondition(
      [&]() { return sm->currentLeafState() == "done"; },
      std::chrono::milliseconds(4000),
      [&]() {
        rclcpp::spin_some(lc_node->get_node_base_interface());
        rclcpp::spin_some(srv_node);
        (void)sm->tick();
      }));
  EXPECT_GE(fib_stub.received_goals.load(), 1);
  EXPECT_GE(bool_stub.request_count.load(), 1);
}

// 验证 RosActionState 与 RosServiceState 空名称异常、构造异常、目标拒绝、默认回调、未受理强切与服务端中途消失
TEST(RosActionServiceTest,
     ActionAndServiceExceptionsGoalRejectAndServerDisappear) {
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("act_svc_edge_node"));
  RosNodeInterfaces ifaces(node);

  // 异常配置用测试动作状态（支持构造目标时抛出标准/非标准异常或使用基类默认反馈回调）
  class ConfigurableActionState
      : public RosActionState<example_interfaces::action::Fibonacci> {
   public:
    // 动作异常注入模式枚举
    enum class ThrowMode { None, StdError, NonStdInt };

    // 构造可配置异常注入动作状态
    ConfigurableActionState(StateId id,
                            RosNodeInterfaces ifs,
                            const std::string& action_name,
                            ThrowMode mode)
        : RosActionState<example_interfaces::action::Fibonacci>(
              std::move(id), std::move(ifs), action_name),
          mode_(mode) {}

    // 按模式构造目标或注入异常
    Goal buildGoal(StateContext&) override {
      if (mode_ == ThrowMode::StdError) {
        throw std::runtime_error("buildGoal std");
      }
      if (mode_ == ThrowMode::NonStdInt) {
        throw 42;
      }
      Goal g;
      g.order = 2;
      return g;
    }

   private:
    // 当前异常注入模式
    ThrowMode mode_;
  };

  // 异常配置用测试服务状态（支持构造请求抛出异常或返回空指针，以及使用基类默认响应回调）
  class ConfigurableServiceState
      : public RosServiceState<example_interfaces::srv::SetBool> {
   public:
    // 服务异常注入模式枚举
    enum class ThrowMode { None, StdError, NonStdInt, ReturnNull };

    // 构造可配置异常注入服务状态
    ConfigurableServiceState(StateId id,
                             RosNodeInterfaces ifs,
                             const std::string& service_name,
                             ThrowMode mode)
        : RosServiceState<example_interfaces::srv::SetBool>(
              std::move(id), std::move(ifs), service_name),
          mode_(mode) {}

    // 按模式构造请求或注入异常
    SharedRequest buildRequest(StateContext&) override {
      if (mode_ == ThrowMode::StdError) {
        throw std::runtime_error("buildRequest std");
      }
      if (mode_ == ThrowMode::NonStdInt) {
        throw 99;
      }
      if (mode_ == ThrowMode::ReturnNull) {
        return nullptr;
      }
      SharedRequest req = std::make_shared<Request>();
      req->data = true;
      return req;
    }

   private:
    // 当前异常注入模式
    ThrowMode mode_;
  };

  // 1. 空动作名与空服务名构造必须抛出 std::invalid_argument
  EXPECT_THROW(
      (ConfigurableActionState("bad_act", ifaces, "",
                               ConfigurableActionState::ThrowMode::None)),
      std::invalid_argument);
  EXPECT_THROW(
      (ConfigurableServiceState("bad_svc", ifaces, "",
                                ConfigurableServiceState::ThrowMode::None)),
      std::invalid_argument);

  // 2. buildGoal 抛标准与非标准异常均安全转移到 fail_state
  const std::string dummy_act = "/" + uniqueName("dummy_fib");
  StubFibonacciServer dummy_fib_stub(node, dummy_act);
  {
    StateMachineBuilder b;
    b.addState(std::make_shared<ConfigurableActionState>(
                   "act_std", ifaces, dummy_act,
                   ConfigurableActionState::ThrowMode::StdError))
        .addState(std::make_shared<ConfigurableActionState>(
                      "act_int", ifaces, dummy_act,
                      ConfigurableActionState::ThrowMode::NonStdInt))
        .addLambdaState("fail_state", [](LambdaState&) {})
        .setInitialState("act_std")
        .onFail("act_std", "fail_state")
        .onFail("act_int", "fail_state");
    std::unique_ptr<StateMachine> sm = b.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "fail_state");

    ASSERT_EQ(sm->switchTask("act_int"), ErrorCode::Ok);
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "fail_state");
  }

  // 3. buildRequest 抛标准/非标准异常与返回 nullptr 均安全转移到 fail_state，且默认 onResponse 生效
  const std::string dummy_srv = "/" + uniqueName("dummy_bool");
  StubSetBoolServer dummy_bool_stub(node, dummy_srv);
  {
    StateMachineBuilder b;
    b.addState(std::make_shared<ConfigurableServiceState>(
                   "svc_std", ifaces, dummy_srv,
                   ConfigurableServiceState::ThrowMode::StdError))
        .addState(std::make_shared<ConfigurableServiceState>(
                      "svc_int", ifaces, dummy_srv,
                      ConfigurableServiceState::ThrowMode::NonStdInt))
        .addState(std::make_shared<ConfigurableServiceState>(
                      "svc_null", ifaces, dummy_srv,
                      ConfigurableServiceState::ThrowMode::ReturnNull))
        .addState(std::make_shared<ConfigurableServiceState>(
                      "svc_ok", ifaces, dummy_srv,
                      ConfigurableServiceState::ThrowMode::None))
        .addLambdaState("fail_state", [](LambdaState&) {})
        .addLambdaState("ok_state", [](LambdaState&) {})
        .setInitialState("svc_std")
        .onFail("svc_std", "fail_state")
        .onFail("svc_int", "fail_state")
        .onFail("svc_null", "fail_state")
        .onDone("svc_ok", "ok_state");
    std::unique_ptr<StateMachine> sm = b.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "fail_state");

    ASSERT_EQ(sm->switchTask("svc_int"), ErrorCode::Ok);
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "fail_state");

    ASSERT_EQ(sm->switchTask("svc_null"), ErrorCode::Ok);
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "fail_state");

    ASSERT_EQ(sm->switchTask("svc_ok"), ErrorCode::Ok);
    ASSERT_TRUE(waitForCondition(
        [&]() { return sm->currentLeafState() == "ok_state"; },
        std::chrono::milliseconds(3000),
        [&]() {
          rclcpp::spin_some(node);
          (void)sm->tick();
        }));
  }

  // 4. 服务端拒绝目标时触发基类默认 onGoalRejected，且基类默认 onFeedback 不崩溃
  {
    const std::string rej_act = "/" + uniqueName("rej_fib");
    auto rej_srv =
        rclcpp_action::create_server<example_interfaces::action::Fibonacci>(
            node, rej_act,
            [](const rclcpp_action::GoalUUID&,
               std::shared_ptr<const example_interfaces::action::Fibonacci::Goal>) {
              return rclcpp_action::GoalResponse::REJECT;
            },
            [](const std::shared_ptr<rclcpp_action::ServerGoalHandle<
                   example_interfaces::action::Fibonacci>>) {
              return rclcpp_action::CancelResponse::ACCEPT;
            },
            [](const std::shared_ptr<rclcpp_action::ServerGoalHandle<
                   example_interfaces::action::Fibonacci>>) {});
    (void)rej_srv;

    StateMachineBuilder b;
    b.addState(std::make_shared<ConfigurableActionState>(
                   "act_rej", ifaces, rej_act,
                   ConfigurableActionState::ThrowMode::None))
        .addLambdaState("rejected_fail", [](LambdaState&) {})
        .setInitialState("act_rej")
        .onFail("act_rej", "rejected_fail");
    std::unique_ptr<StateMachine> sm = b.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    ASSERT_TRUE(waitForCondition(
        [&]() { return sm->currentLeafState() == "rejected_fail"; },
        std::chrono::milliseconds(3000),
        [&]() {
          rclcpp::spin_some(node);
          (void)sm->tick();
        }));
  }

  // 5. ForceImmediate 抢占在 goal_response_callback 到达前退出，及服务端运行中途析构消失
  {
    const std::string race_act = "/" + uniqueName("race_fib");
    auto race_stub = std::make_unique<StubFibonacciServer>(node, race_act);
    race_stub->hold_until_released.store(true);
    auto act_state = std::make_shared<ConfigurableActionState>(
        "act_race", ifaces, race_act, ConfigurableActionState::ThrowMode::None);

    StateMachineBuilder b;
    b.addState(act_state)
        .addLambdaState("other", [](LambdaState&) {})
        .setInitialState("act_race");
    std::unique_ptr<StateMachine> sm = b.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    // 尚未 spin 接收 goal_response 即 ForceImmediate 强切到 other
    ASSERT_EQ(sm->switchTask("other", PreemptPolicy::ForceImmediate),
              ErrorCode::Ok);
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "other");

    // 自旋消化晚到的 goal_response 并验证目标被取消且未扰动 other 状态
    race_stub->release();
    for (int i = 0; i < 15; ++i) {
      rclcpp::spin_some(node);
      (void)sm->tick();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_EQ(sm->currentLeafState(), "other");

    // 再切回 act_race 后在执行中途销毁服务端，验证状态机与析构均安全
    ASSERT_EQ(sm->switchTask("act_race"), ErrorCode::Ok);
    ASSERT_TRUE(waitForCondition(
        [&]() { return race_stub->received_goals.load() >= 2; },
        std::chrono::milliseconds(3000),
        [&]() {
          rclcpp::spin_some(node);
          (void)sm->tick();
        }));
    race_stub.reset();
    for (int i = 0; i < 10; ++i) {
      rclcpp::spin_some(node);
      (void)sm->tick();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    (void)sm->stop();
  }
}

}  // 结束匿名命名空间
