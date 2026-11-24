#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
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
#include "easy_sm_ros/sm_node.hpp"
#include "example_interfaces/action/fibonacci.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros_test_helpers.hpp"

namespace {

using namespace easy_sm::core;
using namespace easy_sm::ros;
using namespace easy_sm_ros_test;

// 注册全局 ROS 2 测试环境实例
::testing::Environment* const g_ros_env =
    ::testing::AddGlobalTestEnvironment(new RosGlobalEnv());

// 需要 2 个异步清理周期的状态类，用于验证 ~/switch_task 回调组无死锁
class TwoTickAsyncCleanupState : public StateBase {
 public:
  // 构造异步清理测试状态
  explicit TwoTickAsyncCleanupState(StateId id) : StateBase(std::move(id)) {}

  // 进入状态时复位清理计数
  void onEnter(StateContext&) override { cleanup_ticks_ = 0; }

  // 收到抢占请求后返回 AsyncCleanup 进入两阶段清理
  PreemptAck onPreemptRequested(StateContext&, const std::string&) override {
    return PreemptAck::AsyncCleanup;
  }

  // 推进清理过程，第 2 个 tick 完成清理
  PreemptCleanupStatus onPreemptUpdate(StateContext&, Duration) override {
    ++cleanup_ticks_;
    return (cleanup_ticks_ >= 2) ? PreemptCleanupStatus::CleanedUp
                                 : PreemptCleanupStatus::InProgress;
  }

 private:
  // 已执行的异步清理步数
  int cleanup_ticks_{0};
};

// 用于测试多线程执行器安全销毁停机的 Fibonacci 动作状态
class TeardownFibActionState
    : public RosActionState<example_interfaces::action::Fibonacci> {
 public:
  // 构造停机测试动作状态
  TeardownFibActionState(StateId id,
                         RosNodeInterfaces interfaces,
                         const std::string& action_name)
      : RosActionState<example_interfaces::action::Fibonacci>(
            std::move(id), std::move(interfaces), action_name) {}

  // 构造动作目标请求
  Goal buildGoal(StateContext&) override {
    // 构造计算 2 阶斐波那契数的目标
    Goal goal;
    goal.order = 2;
    return goal;
  }
};

// 构造测试 KeyValue 消息的辅助函数
easy_sm_msgs::msg::KeyValue makeKv(const std::string& key,
                                   const std::string& value,
                                   const std::string& type_hint) {
  // 构造并填充 KeyValue 字段
  easy_sm_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = value;
  kv.type_hint = type_hint;
  return kv;
}

// 验证 ~/transitions 审计话题与 ~/status TransientLocal 迟到订阅语义
TEST(RosBridgeTest, BridgeTopicsStatusTransientLocalAndTransitions) {
  // 唯一宿主节点名称
  const std::string host_name = uniqueName("bridge_topic_host");
  // 创建宿主节点与客户端节点
  rclcpp::Node::SharedPtr host = std::make_shared<rclcpp::Node>(host_name);
  // 创建观测客户端节点
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>(uniqueName("bridge_topic_cli"));

  // 装配简单两状态测试状态机
  StateMachineBuilder builder;
  builder.addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A")
      .addTransition("A", "ev.go", "B");

  // 挂载并启动桥接器
  RosStateMachineBridge bridge(host, builder.build());
  ASSERT_EQ(bridge.start(), ErrorCode::Ok);

  // 启动多线程执行器
  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(host);
  exec_guard.addNode(client);
  exec_guard.start();

  // 订阅 ~/transitions 话题
  std::atomic<bool> got_transition{false};
  // 转移话题订阅器指针
  rclcpp::Subscription<easy_sm_msgs::msg::TransitionEvent>::SharedPtr tr_sub =
      client->create_subscription<easy_sm_msgs::msg::TransitionEvent>(
          "/" + host_name + "/transitions", 10,
          [&got_transition](
              const easy_sm_msgs::msg::TransitionEvent::SharedPtr msg) {
            if (msg->accepted && msg->from_state == "A" &&
                msg->to_state == "B" && msg->event_id == "ev.go") {
              got_transition.store(true);
            }
          });

  // 通过 ~/post_event 触发 A -> B 转移
  rclcpp::Client<easy_sm_msgs::srv::PostEvent>::SharedPtr post_cli =
      client->create_client<easy_sm_msgs::srv::PostEvent>("/" + host_name +
                                                          "/post_event");
  ASSERT_TRUE(post_cli->wait_for_service(std::chrono::seconds(3)));

  // 构造并发送事件请求
  auto post_req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
  post_req->event_id = "ev.go";
  post_req->priority = easy_sm_msgs::srv::PostEvent::Request::PRIORITY_NORMAL;
  // 异步请求结果
  auto post_fut = post_cli->async_send_request(post_req);
  ASSERT_EQ(post_fut.wait_for(std::chrono::seconds(3)),
            std::future_status::ready);
  EXPECT_TRUE(post_fut.get()->accepted);

  ASSERT_TRUE(waitForCondition([&]() { return got_transition.load(); },
                               std::chrono::milliseconds(3000)));

  // 转移完成且周期发布关闭/间隔之外，延迟订阅 ~/status 仍应通过 TransientLocal 收到 B
  std::atomic<bool> got_latched_b{false};
  // 配置 TransientLocal 可靠 QoS
  rclcpp::QoS status_qos(1);
  status_qos.transient_local().reliable();
  // 延迟加入的 ~/status 订阅器
  rclcpp::Subscription<easy_sm_msgs::msg::StateMachineStatus>::SharedPtr st_sub =
      client->create_subscription<easy_sm_msgs::msg::StateMachineStatus>(
          "/" + host_name + "/status", status_qos,
          [&got_latched_b](
              const easy_sm_msgs::msg::StateMachineStatus::SharedPtr msg) {
            if (msg->running && msg->state.leaf_state == "B") {
              got_latched_b.store(true);
            }
          });

  EXPECT_TRUE(waitForCondition([&]() { return got_latched_b.load(); },
                               std::chrono::milliseconds(3000)));

  exec_guard.stop();
  (void)bridge.stop();
}

// 验证 ~/post_event 优先级、黑板载荷写入及越界枚举与非法 KeyValue 校验
TEST(RosBridgeTest, BridgePostEventValidationAndPriorities) {
  // 唯一宿主节点名称
  const std::string host_name = uniqueName("bridge_post_host");
  // 创建宿主与客户端节点
  rclcpp::Node::SharedPtr host = std::make_shared<rclcpp::Node>(host_name);
  // 客户端节点
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>(uniqueName("bridge_post_cli"));

  // 记录状态进入时从载荷读出的整型参数
  std::atomic<int> captured_param{0};
  // 装配状态机
  StateMachineBuilder builder;
  builder
      .addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B",
                      [&captured_param](LambdaState& s) {
                        s.onEnter([&captured_param](StateContext& ctx) {
                          // 获取触发转移的事件指针
                          const Event* ev = ctx.triggerEvent();
                          if (ev != nullptr && ev->payload != nullptr) {
                            // 从载荷中提取目标整数值
                            const int val = ev->payload->getOr<int>("speed", 0);
                            captured_param.store(val);
                            ctx.blackboard().setGlobal<int>("speed", val);
                          }
                        });
                      })
      .setInitialState("A")
      .addTransition("A", "ev.go", "B")
      .addGlobalTransition("ev.estop", "A");

  // 启动桥接器
  RosStateMachineBridge bridge(host, builder.build());
  ASSERT_EQ(bridge.start(), ErrorCode::Ok);

  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(host);
  exec_guard.addNode(client);
  exec_guard.start();

  // 创建 ~/post_event 客户端
  rclcpp::Client<easy_sm_msgs::srv::PostEvent>::SharedPtr post_cli =
      client->create_client<easy_sm_msgs::srv::PostEvent>("/" + host_name +
                                                          "/post_event");
  ASSERT_TRUE(post_cli->wait_for_service(std::chrono::seconds(3)));

  // 1. 合法带 int 参数的普通事件
  {
    auto req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
    req->event_id = "ev.go";
    req->priority = easy_sm_msgs::srv::PostEvent::Request::PRIORITY_NORMAL;
    req->params.push_back(makeKv("speed", "42", "int"));
    auto resp = post_cli->async_send_request(req).get();
    EXPECT_TRUE(resp->accepted);
    EXPECT_EQ(resp->error_code, 0);
  }
  EXPECT_TRUE(waitForCondition([&]() { return captured_param.load() == 42; },
                               std::chrono::milliseconds(3000)));

  // 2. 合法 Critical 急停优先级事件
  {
    auto req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
    req->event_id = "ev.estop";
    req->priority = easy_sm_msgs::srv::PostEvent::Request::PRIORITY_CRITICAL;
    auto resp = post_cli->async_send_request(req).get();
    EXPECT_TRUE(resp->accepted);
  }

  // 3. 越界 priority = 255 应安全拒绝
  {
    auto req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
    req->event_id = "ev.go";
    req->priority = 255u;
    auto resp = post_cli->async_send_request(req).get();
    EXPECT_FALSE(resp->accepted);
    EXPECT_EQ(resp->error_code, static_cast<int32_t>(ErrorCode::InvalidArgument));
    EXPECT_FALSE(resp->message.empty());
  }

  // 4. 未知 type_hint 与非法整型字符串应安全拒绝且不崩溃
  {
    auto req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
    req->event_id = "ev.go";
    req->priority = 1u;
    req->params.push_back(makeKv("x", "1", "unknown_hint"));
    auto resp = post_cli->async_send_request(req).get();
    EXPECT_FALSE(resp->accepted);
    EXPECT_EQ(resp->error_code, static_cast<int32_t>(ErrorCode::InvalidArgument));
  }
  {
    auto req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
    req->event_id = "ev.go";
    req->priority = 1u;
    req->params.push_back(makeKv("x", "abc", "int"));
    auto resp = post_cli->async_send_request(req).get();
    EXPECT_FALSE(resp->accepted);
    EXPECT_EQ(resp->error_code, static_cast<int32_t>(ErrorCode::InvalidArgument));
  }

  exec_guard.stop();
  (void)bridge.stop();
}

// 验证 ~/switch_task 在 AsyncCleanup 期间无死锁完成切换与边界参数校验
TEST(RosBridgeTest, BridgeSwitchTaskAsyncCleanupNoDeadlockAndValidation) {
  // 唯一宿主节点名称
  const std::string host_name = uniqueName("bridge_sw_host");
  // 创建宿主与客户端节点
  rclcpp::Node::SharedPtr host = std::make_shared<rclcpp::Node>(host_name);
  // 客户端节点
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>(uniqueName("bridge_sw_cli"));

  // 装配包含 2 步异步清理状态的状态机
  StateMachineBuilder builder;
  builder.addState(std::make_shared<TwoTickAsyncCleanupState>("A"))
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A");

  // 挂载桥接器（暂不启动，先校验未启动拒绝语义）
  RosStateMachineBridge bridge(host, builder.build());

  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(host);
  exec_guard.addNode(client);
  exec_guard.start();

  // 创建 ~/switch_task 服务客户端
  rclcpp::Client<easy_sm_msgs::srv::SwitchTask>::SharedPtr sw_cli =
      client->create_client<easy_sm_msgs::srv::SwitchTask>("/" + host_name +
                                                           "/switch_task");
  ASSERT_TRUE(sw_cli->wait_for_service(std::chrono::seconds(3)));

  // 1. 未启动时应返回 NotStarted
  {
    auto req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
    req->target_state = "B";
    req->preempt_policy =
        easy_sm_msgs::srv::SwitchTask::Request::PREEMPT_GRACEFUL;
    auto resp = sw_cli->async_send_request(req).get();
    EXPECT_FALSE(resp->accepted);
    EXPECT_EQ(resp->error_code, static_cast<int32_t>(ErrorCode::NotStarted));
  }

  // 启动状态机并检验 AsyncCleanup 延迟响应无死锁完成
  ASSERT_EQ(bridge.start(), ErrorCode::Ok);
  {
    auto req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
    req->target_state = "B";
    req->preempt_policy =
        easy_sm_msgs::srv::SwitchTask::Request::PREEMPT_GRACEFUL;
    req->reason = "test_async_cleanup";
    auto fut = sw_cli->async_send_request(req);
    ASSERT_EQ(fut.wait_for(std::chrono::seconds(3)), std::future_status::ready);
    auto resp = fut.get();
    EXPECT_TRUE(resp->accepted);
    EXPECT_EQ(resp->previous_state, "A");
    EXPECT_EQ(resp->error_code, 0);
  }

  // 2. 越界 preempt_policy = 99 应安全拒绝
  {
    auto req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
    req->target_state = "A";
    req->preempt_policy = 99u;
    auto resp = sw_cli->async_send_request(req).get();
    EXPECT_FALSE(resp->accepted);
    EXPECT_EQ(resp->error_code, static_cast<int32_t>(ErrorCode::InvalidArgument));
  }

  exec_guard.stop();
  (void)bridge.stop();
}

// 验证 ~/get_status 黑板开关与 ~/list_states 多格式状态图导出
TEST(RosBridgeTest, BridgeGetStatusBlackboardAndListStatesFormats) {
  // 唯一宿主节点名称
  const std::string host_name = uniqueName("bridge_query_host");
  // 创建宿主与客户端节点
  rclcpp::Node::SharedPtr host = std::make_shared<rclcpp::Node>(host_name);
  // 客户端节点
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>(uniqueName("bridge_query_cli"));

  // 装配层次化状态机
  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addCompositeState("patrol", "patrol/step1", HistoryMode::Deep)
      .addLambdaState("patrol/step1", [](LambdaState&) {}, "patrol")
      .setInitialState("idle")
      .addTransition("idle", "ev.start", "patrol");

  // 预设黑板数据
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  sm->blackboard()->set<int>("loop_count", 9);
  sm->blackboard()->set<std::string>("zone", "north");

  RosStateMachineBridge bridge(host, std::move(sm));
  ASSERT_EQ(bridge.start(), ErrorCode::Ok);

  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(host);
  exec_guard.addNode(client);
  exec_guard.start();

  // 创建 ~/get_status 与 ~/list_states 客户端
  rclcpp::Client<easy_sm_msgs::srv::GetStatus>::SharedPtr st_cli =
      client->create_client<easy_sm_msgs::srv::GetStatus>("/" + host_name +
                                                          "/get_status");
  // 查询状态列表客户端
  rclcpp::Client<easy_sm_msgs::srv::ListStates>::SharedPtr ls_cli =
      client->create_client<easy_sm_msgs::srv::ListStates>("/" + host_name +
                                                           "/list_states");
  ASSERT_TRUE(st_cli->wait_for_service(std::chrono::seconds(3)));
  ASSERT_TRUE(ls_cli->wait_for_service(std::chrono::seconds(3)));

  // 1. include_blackboard = true 应返回黑板键值对
  {
    auto req = std::make_shared<easy_sm_msgs::srv::GetStatus::Request>();
    req->include_blackboard = true;
    auto resp = st_cli->async_send_request(req).get();
    EXPECT_TRUE(resp->status.running);
    EXPECT_EQ(resp->status.state.leaf_state, "idle");
    EXPECT_EQ(resp->blackboard_summary.size(), 2u);
  }

  // 2. include_blackboard = false 应返回空摘要
  {
    auto req = std::make_shared<easy_sm_msgs::srv::GetStatus::Request>();
    req->include_blackboard = false;
    auto resp = st_cli->async_send_request(req).get();
    EXPECT_TRUE(resp->blackboard_summary.empty());
  }

  // 3. ~/list_states 支持 mermaid、dot 与优雅处理未知格式
  {
    auto req = std::make_shared<easy_sm_msgs::srv::ListStates::Request>();
    req->graph_format = "mermaid";
    auto resp = ls_cli->async_send_request(req).get();
    EXPECT_EQ(resp->states.size(), 3u);
    EXPECT_NE(resp->graph_text.find("stateDiagram-v2"), std::string::npos);
  }
  {
    auto req = std::make_shared<easy_sm_msgs::srv::ListStates::Request>();
    req->graph_format = "dot";
    auto resp = ls_cli->async_send_request(req).get();
    EXPECT_NE(resp->graph_text.find("digraph"), std::string::npos);
  }
  {
    auto req = std::make_shared<easy_sm_msgs::srv::ListStates::Request>();
    req->graph_format = "json_unsupported";
    auto resp = ls_cli->async_send_request(req).get();
    EXPECT_EQ(resp->states.size(), 3u);
    EXPECT_TRUE(resp->graph_text.empty());
  }

  exec_guard.stop();
  (void)bridge.stop();
}

// 验证 ~/execute_task Action 成功反馈、参数校验、执行超时与客户端取消
TEST(RosBridgeTest, BridgeExecuteTaskFeedbackSucceededValidationTimeoutCancel) {
  // 唯一宿主节点名称
  const std::string host_name = uniqueName("bridge_exec_host");
  // 创建宿主与客户端节点
  rclcpp::Node::SharedPtr host = std::make_shared<rclcpp::Node>(host_name);
  // 客户端节点
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>(uniqueName("bridge_exec_cli"));

  // 记录 fast_task 第几次 tick 返回成功
  std::atomic<int> fast_ticks{0};
  // 装配包含快任务与慢任务的状态机
  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("fast_task",
                      [&fast_ticks](LambdaState& s) {
                        s.onEnter([&fast_ticks](StateContext&) {
                          fast_ticks.store(0);
                        });
                        s.onUpdate([&fast_ticks](StateContext&, Duration) {
                          if (fast_ticks.fetch_add(1) >= 1) {
                            return UpdateResult::Succeeded;
                          }
                          return UpdateResult::Running;
                        });
                      })
      .addLambdaState("slow_task",
                      [](LambdaState& s) {
                        s.onUpdate([](StateContext&, Duration) {
                          return UpdateResult::Running;
                        });
                      })
      .addLambdaState("done", [](LambdaState&) {})
      .setInitialState("idle")
      .onDone("fast_task", "done");

  RosStateMachineBridge bridge(host, builder.build());
  ASSERT_EQ(bridge.start(), ErrorCode::Ok);

  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(host);
  exec_guard.addNode(client);
  exec_guard.start();

  // 创建 ~/execute_task Action 客户端
  rclcpp_action::Client<easy_sm_msgs::action::ExecuteTask>::SharedPtr act_cli =
      rclcpp_action::create_client<easy_sm_msgs::action::ExecuteTask>(
          client, "/" + host_name + "/execute_task");
  ASSERT_TRUE(act_cli->wait_for_action_server(std::chrono::seconds(3)));

  // 1. 正常执行 fast_task：接收反馈并成功返回
  {
    std::atomic<int> fb_count{0};
    // 目标发送选项
    rclcpp_action::Client<easy_sm_msgs::action::ExecuteTask>::SendGoalOptions
        opts;
    opts.feedback_callback =
        [&fb_count](
            rclcpp_action::ClientGoalHandle<
                easy_sm_msgs::action::ExecuteTask>::SharedPtr,
            const std::shared_ptr<
                const easy_sm_msgs::action::ExecuteTask::Feedback>&) {
          fb_count.fetch_add(1);
        };
    easy_sm_msgs::action::ExecuteTask::Goal goal;
    goal.target_state = "fast_task";
    goal.timeout_sec = 5.0f;
    auto gh_fut = act_cli->async_send_goal(goal, opts);
    ASSERT_EQ(gh_fut.wait_for(std::chrono::seconds(3)),
              std::future_status::ready);
    auto gh = gh_fut.get();
    ASSERT_NE(gh, nullptr);
    auto res = act_cli->async_get_result(gh).get();
    EXPECT_EQ(res.code, rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_TRUE(res.result->success);
    EXPECT_EQ(res.result->final_state, "done");
    EXPECT_GE(fb_count.load(), 1);
  }

  // 2. 负超时与 NaN 超时以及不存在的目标状态应被拒绝
  {
    easy_sm_msgs::action::ExecuteTask::Goal neg_goal;
    neg_goal.target_state = "slow_task";
    neg_goal.timeout_sec = -1.0f;
    EXPECT_EQ(act_cli->async_send_goal(neg_goal).get(), nullptr);

    easy_sm_msgs::action::ExecuteTask::Goal nan_goal;
    nan_goal.target_state = "slow_task";
    nan_goal.timeout_sec = std::numeric_limits<float>::quiet_NaN();
    EXPECT_EQ(act_cli->async_send_goal(nan_goal).get(), nullptr);

    easy_sm_msgs::action::ExecuteTask::Goal missing_goal;
    missing_goal.target_state = "non_existent";
    missing_goal.timeout_sec = 1.0f;
    EXPECT_EQ(act_cli->async_send_goal(missing_goal).get(), nullptr);
  }

  // 3. slow_task 触发 0.12s 超时
  {
    easy_sm_msgs::action::ExecuteTask::Goal goal;
    goal.target_state = "slow_task";
    goal.timeout_sec = 0.12f;
    auto gh = act_cli->async_send_goal(goal).get();
    ASSERT_NE(gh, nullptr);
    auto res = act_cli->async_get_result(gh).get();
    EXPECT_EQ(res.code, rclcpp_action::ResultCode::ABORTED);
    EXPECT_FALSE(res.result->success);
    EXPECT_EQ(res.result->error_code, static_cast<int32_t>(ErrorCode::Timeout));
  }

  // 4. 客户端中途取消 slow_task
  {
    easy_sm_msgs::action::ExecuteTask::Goal goal;
    goal.target_state = "slow_task";
    goal.timeout_sec = 5.0f;
    auto gh = act_cli->async_send_goal(goal).get();
    ASSERT_NE(gh, nullptr);
    ASSERT_TRUE(waitForCondition(
        [&]() { return bridge.stateMachine()->currentLeafState() == "slow_task"; },
        std::chrono::milliseconds(3000)));
    (void)act_cli->async_cancel_goal(gh).get();
    auto res = act_cli->async_get_result(gh).get();
    EXPECT_EQ(res.code, rclcpp_action::ResultCode::CANCELED);
    EXPECT_FALSE(res.result->success);
  }

  exec_guard.stop();
  (void)bridge.stop();
}

// 验证 LifecycleNode 完整生命周期映射与未激活时的安全拒绝语义
TEST(RosBridgeTest, BridgeLifecycleNodeMappingAndInactiveRejections) {
  // 唯一生命周期节点名称
  const std::string lc_name = uniqueName("bridge_lc_host");
  // 创建生命周期节点与客户端节点
  rclcpp_lifecycle::LifecycleNode::SharedPtr lc_node =
      std::make_shared<rclcpp_lifecycle::LifecycleNode>(lc_name);
  // 客户端节点
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>(uniqueName("bridge_lc_cli"));

  // 装配状态机
  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("work", [](LambdaState&) {})
      .setInitialState("idle")
      .addTransition("idle", "ev.work", "work");

  RosStateMachineBridge bridge(lc_node, builder.build());

  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(lc_node->get_node_base_interface());
  exec_guard.addNode(client);
  exec_guard.start();

  // 创建查询与控制客户端
  auto st_cli = client->create_client<easy_sm_msgs::srv::GetStatus>(
      "/" + lc_name + "/get_status");
  // 事件投递客户端
  auto post_cli = client->create_client<easy_sm_msgs::srv::PostEvent>(
      "/" + lc_name + "/post_event");
  // 任务切换客户端
  auto sw_cli = client->create_client<easy_sm_msgs::srv::SwitchTask>(
      "/" + lc_name + "/switch_task");
  ASSERT_TRUE(st_cli->wait_for_service(std::chrono::seconds(3)));

  // 配置但尚未激活：running=false，且控制请求应被拒绝
  ASSERT_EQ(lc_node->configure().id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_FALSE(
      st_cli->async_send_request(
                std::make_shared<easy_sm_msgs::srv::GetStatus::Request>())
          .get()
          ->status.running);
  {
    auto p_req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
    p_req->event_id = "ev.work";
    p_req->priority = 1u;
    auto p_resp = post_cli->async_send_request(p_req).get();
    EXPECT_FALSE(p_resp->accepted);
    EXPECT_EQ(p_resp->error_code, static_cast<int32_t>(ErrorCode::NotStarted));
  }

  // 激活生命周期：状态机启动并成功切换至 work
  ASSERT_EQ(lc_node->activate().id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_TRUE(
      st_cli->async_send_request(
                std::make_shared<easy_sm_msgs::srv::GetStatus::Request>())
          .get()
          ->status.running);
  {
    auto sw_req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
    sw_req->target_state = "work";
    sw_req->preempt_policy = 1u;
    auto sw_resp = sw_cli->async_send_request(sw_req).get();
    EXPECT_TRUE(sw_resp->accepted);
  }

  // 停用生命周期：状态机停止并再次拒绝控制请求
  ASSERT_EQ(lc_node->deactivate().id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_FALSE(
      st_cli->async_send_request(
                std::make_shared<easy_sm_msgs::srv::GetStatus::Request>())
          .get()
          ->status.running);

  // 清理后重新配置与激活：状态机应重置回初始状态 idle
  ASSERT_EQ(lc_node->cleanup().id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(lc_node->configure().id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(lc_node->activate().id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(
      st_cli->async_send_request(
                std::make_shared<easy_sm_msgs::srv::GetStatus::Request>())
          .get()
          ->status.state.leaf_state,
      "idle");

  exec_guard.stop();
}

// 验证在活跃 ExecuteTask 与 RosActionState 运行时取消执行器并销毁对象无悬挂线程
TEST(RosBridgeTest, ExecutorTeardownWhileExecuteTaskAndActionStateActive) {
  // 唯一宿主节点名称
  const std::string host_name = uniqueName("bridge_td_host");
  // 创建宿主与客户端节点
  rclcpp::Node::SharedPtr host = std::make_shared<rclcpp::Node>(host_name);
  // 客户端节点
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>(uniqueName("bridge_td_cli"));

  // 启动挂起型动作桩服务端
  const std::string fib_name = "/" + uniqueName("td_fib");
  StubFibonacciServer fib_stub(host, fib_name);
  fib_stub.hold_until_released.store(true);

  // 装配包含动作状态的状态机
  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addState(std::make_shared<TeardownFibActionState>(
          "fib_task", RosNodeInterfaces(host), fib_name))
      .setInitialState("idle");

  // 启动桥接器
  RosStateMachineBridge bridge(host, builder.build());
  ASSERT_EQ(bridge.start(), ErrorCode::Ok);

  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(host);
  exec_guard.addNode(client);
  exec_guard.start();

  // 通过 ~/execute_task 触发进入 fib_task 并保持在活跃挂起状态
  auto act_cli =
      rclcpp_action::create_client<easy_sm_msgs::action::ExecuteTask>(
          client, "/" + host_name + "/execute_task");
  ASSERT_TRUE(act_cli->wait_for_action_server(std::chrono::seconds(3)));

  easy_sm_msgs::action::ExecuteTask::Goal goal;
  goal.target_state = "fib_task";
  goal.timeout_sec = 5.0f;
  auto gh = act_cli->async_send_goal(goal).get();
  ASSERT_NE(gh, nullptr);
  ASSERT_TRUE(
      waitForCondition([&]() { return fib_stub.received_goals.load() >= 1; },
                       std::chrono::milliseconds(3000)));

  // 记录停机开始时刻，验证整个退出过程快速无阻塞
  const std::chrono::steady_clock::time_point t0 =
      std::chrono::steady_clock::now();
  (void)bridge.stop();
  exec_guard.stop();
  fib_stub.release();
  // 计算停机耗费毫秒数
  const std::chrono::milliseconds elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - t0);
  EXPECT_LT(elapsed.count(), 2000);

  // 额外验证 SmNode 独立封装节点可干净构造、运行与停机
  rclcpp::NodeOptions sm_node_opts;
  sm_node_opts.append_parameter_override("autostart", true);
  // 构造独立 SmNode 实例
  std::shared_ptr<SmNode> sm_node = std::make_shared<SmNode>(sm_node_opts);
  ASSERT_NE(sm_node->stateMachine(), nullptr);
  EXPECT_TRUE(sm_node->stateMachine()->isRunning());
  sm_node->shutdown();
  EXPECT_FALSE(sm_node->stateMachine()->isRunning());
}

// 60 次高并发压测：在 ExecuteTask 与 SwitchTask 并发提交的同时调用 stop()/reset()，确保零客户端挂起
TEST(RosBridgeTest, BridgeStopRaceWithConcurrentExecuteTaskAndSwitchTask) {
  // 唯一宿主节点名称
  const std::string host_name = uniqueName("bridge_race_host");
  // 宿主节点
  rclcpp::Node::SharedPtr host = std::make_shared<rclcpp::Node>(host_name);
  // 客户端节点
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>(uniqueName("bridge_race_cli"));

  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("work",
                      [](LambdaState& s) {
                        s.onUpdate([](StateContext&, Duration) {
                          return UpdateResult::Running;
                        });
                      })
      .addLambdaState("other",
                      [](LambdaState& s) {
                        s.onUpdate([](StateContext&, Duration) {
                          return UpdateResult::Running;
                        });
                      })
      .setInitialState("idle");

  BridgeOptions bridge_opts;
  bridge_opts.tick_rate_hz = 100.0;
  bridge_opts.status_publish_rate_hz = 0.0;
  RosStateMachineBridge bridge(host, builder.build(), bridge_opts);

  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(host);
  exec_guard.addNode(client);
  exec_guard.start();

  // 创建 Action 与 Service 客户端
  auto act_cli =
      rclcpp_action::create_client<easy_sm_msgs::action::ExecuteTask>(
          client, "/" + host_name + "/execute_task");
  auto sw_cli = client->create_client<easy_sm_msgs::srv::SwitchTask>(
      "/" + host_name + "/switch_task");
  ASSERT_TRUE(act_cli->wait_for_action_server(std::chrono::seconds(3)));
  ASSERT_TRUE(sw_cli->wait_for_service(std::chrono::seconds(3)));

  // 记录挂起未结算次数
  int execute_hangs = 0;
  int switch_hangs = 0;
  // 压测迭代次数
  constexpr int iterations = 60;

  for (int iter = 0; iter < iterations; ++iter) {
    ASSERT_EQ(bridge.start(), ErrorCode::Ok);

    easy_sm_msgs::action::ExecuteTask::Goal goal;
    goal.target_state = "work";
    goal.timeout_sec = 5.0f;

    auto sw_req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
    sw_req->target_state = "other";
    sw_req->preempt_policy =
        easy_sm_msgs::srv::SwitchTask::Request::PREEMPT_GRACEFUL;

    // 按不同微秒抖动错峰拉起 stop()/reset() 与并发客户端请求
    const int jitter_us = (iter % 3) * 80;
    std::promise<void> go_promise;
    std::shared_future<void> go_sig = go_promise.get_future().share();

    std::shared_future<rclcpp_action::ClientGoalHandle<
        easy_sm_msgs::action::ExecuteTask>::SharedPtr>
        gh_fut;
    std::future<easy_sm_msgs::srv::SwitchTask::Response::SharedPtr> sw_fut;

    std::thread client_thread([&]() {
      go_sig.wait();
      gh_fut = act_cli->async_send_goal(goal);
      sw_fut = sw_cli->async_send_request(sw_req).future;
    });

    std::thread stop_thread([&]() {
      go_sig.wait();
      if (jitter_us > 0) {
        std::this_thread::sleep_for(std::chrono::microseconds(jitter_us));
      }
      if (iter % 2 == 0) {
        (void)bridge.stop();
      } else {
        (void)bridge.reset();
      }
    });

    go_promise.set_value();
    client_thread.join();
    stop_thread.join();

    if (gh_fut.wait_for(std::chrono::milliseconds(800)) !=
        std::future_status::ready) {
      ++execute_hangs;
    } else {
      auto gh = gh_fut.get();
      if (gh != nullptr) {
        auto res_fut = act_cli->async_get_result(gh);
        if (res_fut.wait_for(std::chrono::milliseconds(800)) !=
            std::future_status::ready) {
          ++execute_hangs;
        } else {
          (void)res_fut.get();
        }
      }
    }

    if (sw_fut.wait_for(std::chrono::milliseconds(800)) !=
        std::future_status::ready) {
      ++switch_hangs;
    } else {
      (void)sw_fut.get();
    }
  }

  EXPECT_EQ(execute_hangs, 0);
  EXPECT_EQ(switch_hangs, 0);

  exec_guard.stop();
}

// 验证 BridgeOptions 前缀、取消回退、事件驱动模式、类型化黑板摘要、动作终结态与自定义 SmNode
TEST(RosBridgeTest,
     BridgeOptionsCancelFallbackPrefixesEventDrivenAndTypedBlackboard) {
  // 用于测试自定义黑板序列化的结构体
  struct CustomDiagTag {
    // 诊断编码
    int code{0};
  };
  Blackboard::registerSerializer<CustomDiagTag>(
      [](const CustomDiagTag& tag) { return "tag:" + std::to_string(tag.code); });

  // 1. 验证不同 namespace_prefix 规范化与单回调组模式（tick_rate_hz=2000 被钳位至 1ms）
  {
    auto node_empty = std::make_shared<rclcpp::Node>(uniqueName("pfx_empty"));
    StateMachineBuilder b1;
    b1.addLambdaState("idle", [](LambdaState&) {}).setInitialState("idle");
    BridgeOptions opts1;
    opts1.namespace_prefix = "";
    opts1.tick_rate_hz = 2000.0;
    opts1.status_publish_rate_hz = 0.0;
    opts1.use_separate_callback_groups = false;
    RosStateMachineBridge br1(node_empty, b1.build(), opts1);
    EXPECT_EQ(br1.start(), ErrorCode::Ok);
    EXPECT_EQ(br1.stop(), ErrorCode::Ok);

    auto node_rel = std::make_shared<rclcpp::Node>(uniqueName("pfx_rel"));
    StateMachineBuilder b2;
    b2.addLambdaState("idle", [](LambdaState&) {}).setInitialState("idle");
    BridgeOptions opts2;
    opts2.namespace_prefix = "ns_rel";
    opts2.tick_rate_hz = 0.0;
    opts2.status_publish_rate_hz = 0.0;
    RosStateMachineBridge br2(node_rel, b2.build(), opts2);
    EXPECT_EQ(br2.start(), ErrorCode::Ok);
    EXPECT_EQ(br2.stop(), ErrorCode::Ok);

    auto node_tilde = std::make_shared<rclcpp::Node>(uniqueName("pfx_tilde"));
    StateMachineBuilder b3;
    b3.addLambdaState("idle", [](LambdaState&) {}).setInitialState("idle");
    BridgeOptions opts3;
    opts3.namespace_prefix = "~";
    opts3.status_publish_rate_hz = 0.0;
    RosStateMachineBridge br3(node_tilde, b3.build(), opts3);
    EXPECT_EQ(br3.start(), ErrorCode::Ok);
    EXPECT_EQ(br3.stop(), ErrorCode::Ok);
  }

  // 2. 验证 cancel_fallback_state、事件驱动 tick_rate_hz=0、类型化黑板摘要及 ExecuteTask 各类终结态
  {
    const std::string host_name = uniqueName("opts_host");
    auto host = std::make_shared<rclcpp::Node>(host_name);
    auto client = std::make_shared<rclcpp::Node>(uniqueName("opts_cli"));

    // 标记抛出异常的观测错误分支是否被触发
    std::atomic<bool> fail_on_next{false};
    StateMachineBuilder builder;
    builder
        .addLambdaState("idle", [](LambdaState&) {})
        .addLambdaState("work",
                        [&fail_on_next](LambdaState& s) {
                          s.onUpdate([&fail_on_next](StateContext&, Duration) {
                            if (fail_on_next.load()) {
                              throw std::runtime_error("work boom");
                            }
                            return UpdateResult::Running;
                          });
                        })
        .addLambdaState("to_state", [](LambdaState&) {}, builtin::kRootStateId,
                        StateConfig(std::chrono::milliseconds(80)))
        .addLambdaState("locked_state",
                        [](LambdaState& s) {
                          s.preemptable(false);
                          s.onUpdate([](StateContext&, Duration) {
                            return UpdateResult::Running;
                          });
                        })
        .addLambdaState("done", [](LambdaState&) {})
        .setInitialState("idle")
        .onFail("work", "done")
        .onTimeout("to_state", "done");

    auto sm = std::shared_ptr<StateMachine>(builder.build());
    ASSERT_NE(sm, nullptr);
    sm->blackboard()->set<bool>("b_flag", true);
    sm->blackboard()->set<int>("i_num", 42);
    sm->blackboard()->set<std::int64_t>("i64_num", 9000000000LL);
    sm->blackboard()->set<double>("d_num", 3.5);
    sm->blackboard()->set<std::string>("s_val", "hello");
    sm->blackboard()->set<CustomDiagTag>("custom_tag", CustomDiagTag{7});

    BridgeOptions opts;
    opts.tick_rate_hz = 25.0;
    opts.status_publish_rate_hz = 0.0;
    opts.namespace_prefix = "/custom_ns";
    opts.cancel_fallback_state = "idle";
    RosStateMachineBridge bridge(host, sm, opts);
    ASSERT_EQ(bridge.start(), ErrorCode::Ok);

    MultiThreadExecGuard exec_guard;
    exec_guard.addNode(host);
    exec_guard.addNode(client);
    exec_guard.start();

    auto st_cli = client->create_client<easy_sm_msgs::srv::GetStatus>(
        "/custom_ns/get_status");
    auto sw_cli = client->create_client<easy_sm_msgs::srv::SwitchTask>(
        "/custom_ns/switch_task");
    auto act_cli =
        rclcpp_action::create_client<easy_sm_msgs::action::ExecuteTask>(
            client, "/custom_ns/execute_task");
    ASSERT_TRUE(st_cli->wait_for_service(std::chrono::seconds(3)));
    ASSERT_TRUE(act_cli->wait_for_action_server(std::chrono::seconds(3)));

    // 校验 GetStatus 导出全部类型化黑板键值
    auto st_req = std::make_shared<easy_sm_msgs::srv::GetStatus::Request>();
    st_req->include_blackboard = true;
    auto st_resp = st_cli->async_send_request(st_req).get();
    EXPECT_GE(st_resp->blackboard_summary.size(), 6u);

    // 校验 cancel_fallback_state：取消 work 后自动切回 idle
    {
      easy_sm_msgs::action::ExecuteTask::Goal goal;
      goal.target_state = "work";
      goal.timeout_sec = 5.0f;
      auto gh = act_cli->async_send_goal(goal).get();
      ASSERT_NE(gh, nullptr);
      ASSERT_TRUE(waitForCondition(
          [&]() { return sm->currentLeafState() == "work"; }));
      (void)act_cli->async_cancel_goal(gh).get();
      auto res = act_cli->async_get_result(gh).get();
      EXPECT_EQ(res.code, rclcpp_action::ResultCode::CANCELED);
      ASSERT_TRUE(waitForCondition(
          [&]() { return sm->currentLeafState() == "idle"; }));
    }

    // 校验 ExecuteTask 内部异常触发 onError 与 kEventStateFailed 终结
    {
      fail_on_next.store(true);
      easy_sm_msgs::action::ExecuteTask::Goal goal;
      goal.target_state = "work";
      goal.timeout_sec = 5.0f;
      auto gh = act_cli->async_send_goal(goal).get();
      ASSERT_NE(gh, nullptr);
      auto res = act_cli->async_get_result(gh).get();
      EXPECT_EQ(res.code, rclcpp_action::ResultCode::ABORTED);
      EXPECT_EQ(res.result->error_code,
                static_cast<int32_t>(ErrorCode::InternalError));
      fail_on_next.store(false);
    }

    // 校验 ExecuteTask 状态驻留超时 kEventStateTimeout 终结
    {
      easy_sm_msgs::action::ExecuteTask::Goal goal;
      goal.target_state = "to_state";
      goal.timeout_sec = 5.0f;
      auto gh = act_cli->async_send_goal(goal).get();
      ASSERT_NE(gh, nullptr);
      auto res = act_cli->async_get_result(gh).get();
      EXPECT_EQ(res.code, rclcpp_action::ResultCode::ABORTED);
      EXPECT_EQ(res.result->error_code,
                static_cast<int32_t>(ErrorCode::Timeout));
    }

    // 校验 ExecuteTask 被 SwitchTask 抢占与不可抢占拒绝
    {
      easy_sm_msgs::action::ExecuteTask::Goal goal;
      goal.target_state = "work";
      goal.timeout_sec = 5.0f;
      auto gh = act_cli->async_send_goal(goal).get();
      ASSERT_NE(gh, nullptr);
      ASSERT_TRUE(waitForCondition(
          [&]() { return sm->currentLeafState() == "work"; }));

      auto sw_req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
      sw_req->target_state = "locked_state";
      sw_req->preempt_policy = 1u;
      ASSERT_TRUE(sw_cli->async_send_request(sw_req).get()->accepted);
      auto res = act_cli->async_get_result(gh).get();
      EXPECT_EQ(res.code, rclcpp_action::ResultCode::ABORTED);
      EXPECT_EQ(res.result->error_code,
                static_cast<int32_t>(ErrorCode::PreemptRejected));
    }

    // 校验从不可抢占状态发起 ExecuteTask 与非法参数校验及运行中 sm_->stop() 中止
    {
      easy_sm_msgs::action::ExecuteTask::Goal rej_goal;
      rej_goal.target_state = "idle";
      rej_goal.timeout_sec = 5.0f;
      auto gh2 = act_cli->async_send_goal(rej_goal).get();
      ASSERT_NE(gh2, nullptr);
      auto res2 = act_cli->async_get_result(gh2).get();
      EXPECT_EQ(res2.code, rclcpp_action::ResultCode::ABORTED);
      EXPECT_EQ(res2.result->error_code,
                static_cast<int32_t>(ErrorCode::PreemptRejected));

      // 非法参数 Goal 应被拒绝
      easy_sm_msgs::action::ExecuteTask::Goal bad_kv_goal;
      bad_kv_goal.target_state = "work";
      bad_kv_goal.params.push_back(makeKv("bad_int", "12abc", "int"));
      EXPECT_EQ(act_cli->async_send_goal(bad_kv_goal).get(), nullptr);

      // 运行 work 期间直接停止底层 sm_ 应优雅中止动作并返回 NotStarted
      ASSERT_EQ(sm->switchTask("work", PreemptPolicy::ForceImmediate),
                ErrorCode::Ok);
      ASSERT_TRUE(waitForCondition(
          [&]() { return sm->currentLeafState() == "work"; }));
      easy_sm_msgs::action::ExecuteTask::Goal mid_goal;
      mid_goal.target_state = "work";
      mid_goal.timeout_sec = 5.0f;
      auto gh3 = act_cli->async_send_goal(mid_goal).get();
      ASSERT_NE(gh3, nullptr);
      ASSERT_EQ(sm->stop(), ErrorCode::Ok);
      auto res3 = act_cli->async_get_result(gh3).get();
      EXPECT_EQ(res3.code, rclcpp_action::ResultCode::ABORTED);
      EXPECT_EQ(res3.result->error_code,
                static_cast<int32_t>(ErrorCode::NotStarted));
    }

    // 校验 applyKeyValuesToBlackboard 全边界矩阵（空键、bool、int/int64/double 溢出与非法字符）
    {
      std::shared_ptr<Blackboard> kv_bb = Blackboard::createRoot();
      // 解析错误信息输出字符串
      std::string err;
      EXPECT_TRUE(applyKeyValuesToBlackboard(
          {makeKv("b1", "1", "bool"), makeKv("b0", "0", "bool"),
           makeKv("i64", "9223372036854775807", "int64")},
          *kv_bb, &err));
      EXPECT_TRUE(kv_bb->getOr<bool>("b1", false));
      EXPECT_FALSE(kv_bb->getOr<bool>("b0", true));

      EXPECT_FALSE(applyKeyValuesToBlackboard({makeKv("", "v", "string")},
                                              *kv_bb, &err));
      EXPECT_FALSE(applyKeyValuesToBlackboard({makeKv("b", "yes", "bool")},
                                              *kv_bb, &err));
      EXPECT_FALSE(
          applyKeyValuesToBlackboard({makeKv("i", "", "int")}, *kv_bb, &err));
      EXPECT_FALSE(applyKeyValuesToBlackboard(
          {makeKv("i", "99999999999999", "int")}, *kv_bb, &err));
      EXPECT_FALSE(
          applyKeyValuesToBlackboard({makeKv("i", "12x", "int")}, *kv_bb, &err));
      EXPECT_FALSE(applyKeyValuesToBlackboard({makeKv("i64", "", "int64")},
                                              *kv_bb, &err));
      EXPECT_FALSE(applyKeyValuesToBlackboard(
          {makeKv("i64", "99999999999999999999999", "int64")}, *kv_bb, &err));
      EXPECT_FALSE(applyKeyValuesToBlackboard({makeKv("d", "", "double")},
                                              *kv_bb, &err));
      EXPECT_FALSE(applyKeyValuesToBlackboard({makeKv("d", "nan", "double")},
                                              *kv_bb, &err));
      EXPECT_FALSE(applyKeyValuesToBlackboard({makeKv("d", "inf", "double")},
                                              *kv_bb, &err));
      EXPECT_FALSE(applyKeyValuesToBlackboard(
          {makeKv("d", "1e999", "double")}, *kv_bb, &err));
    }

    exec_guard.stop();
    (void)bridge.stop();
  }

  // 3. 验证 SmNode 自定义状态机注入构造与 bridge() 访问器及纯事件驱动模式
  {
    StateMachineBuilder custom_b;
    custom_b.addLambdaState("s0", [](LambdaState&) {})
        .addLambdaState("s1", [](LambdaState&) {})
        .setInitialState("s0");
    std::shared_ptr<StateMachine> custom_sm(custom_b.build());
    ASSERT_NE(custom_sm, nullptr);

    rclcpp::NodeOptions sm_opts;
    sm_opts.append_parameter_override("autostart", true);
    sm_opts.append_parameter_override("tick_rate_hz", 0.0);
    auto sm_node = std::make_shared<SmNode>(sm_opts, custom_sm);
    EXPECT_TRUE(sm_node->bridge().stateMachine() == custom_sm);
    EXPECT_TRUE(custom_sm->isRunning());
    sm_node->shutdown();
    EXPECT_FALSE(custom_sm->isRunning());
  }
}

}  // 结束匿名命名空间
