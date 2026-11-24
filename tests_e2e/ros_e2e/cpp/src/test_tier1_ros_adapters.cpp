#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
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
#include "easy_sm_ros/ros_logger.hpp"
#include "easy_sm_ros/ros_service_state.hpp"
#include "easy_sm_ros/ros_state_base.hpp"
#include "example_interfaces/action/fibonacci.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros_e2e_stubs.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace {

using namespace easy_sm::core;
using namespace easy_sm::ros;
using namespace easy_sm_ros_e2e;

// 全局 ROS 2 运行时环境初始化器类
class RosGlobalEnv : public ::testing::Environment {
 public:
  // 在所有测试执行前初始化 rclcpp
  void SetUp() override {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  // 在所有测试结束后关闭 rclcpp
  void TearDown() override {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

// 注册全局 ROS 2 测试环境指针
::testing::Environment* const g_ros_env =
    ::testing::AddGlobalTestEnvironment(new RosGlobalEnv());

// 基于 RosActionState<Fibonacci> 的测试动作状态类
class FibActionTestState
    : public RosActionState<example_interfaces::action::Fibonacci> {
 public:
  // 构造 Fibonacci 测试动作状态
  FibActionTestState(StateId id,
                     const RosNodeInterfaces& interfaces,
                     const std::string& action_name)
      : RosActionState<example_interfaces::action::Fibonacci>(
            std::move(id), interfaces, action_name) {}

  // 构造发送给服务端的 Fibonacci 目标
  Goal buildGoal(StateContext&) override {
    Goal goal;
    goal.order = 3;
    return goal;
  }

  // 接收并累计动作反馈次数
  void onFeedback(StateContext&,
                  const std::shared_ptr<const Feedback>&) override {
    feedback_count.fetch_add(1);
  }

  // 动作完成后根据结果码投递内部事件
  void onResult(StateContext& ctx, const WrappedResult& result) override {
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
      ctx.postEventIfCurrent(ctx.epoch(), Event::make("ev.fib_ok"));
    } else {
      ctx.postEventIfCurrent(ctx.epoch(), Event::make("ev.fib_fail"));
    }
  }

  // 收到的反馈消息计数
  std::atomic<int> feedback_count{0};
};

// 基于 RosServiceState<SetBool> 的测试服务状态类
class SetBoolServiceTestState : public RosServiceState<std_srvs::srv::SetBool> {
 public:
  // 构造 SetBool 测试服务状态
  SetBoolServiceTestState(StateId id,
                          const RosNodeInterfaces& interfaces,
                          const std::string& service_name)
      : RosServiceState<std_srvs::srv::SetBool>(std::move(id), interfaces,
                                                service_name) {}

  // 构造异步服务请求消息
  std::shared_ptr<Request> buildRequest(StateContext&) override {
    std::shared_ptr<Request> req = std::make_shared<Request>();
    req->data = true;
    return req;
  }

  // 收到服务响应后按当前执行世代投递完成事件
  void onResponse(StateContext& ctx,
                  const std::shared_ptr<Response>& resp) override {
    if (resp && resp->success) {
      ctx.postEventIfCurrent(ctx.epoch(), Event::make("ev.svc_ok"));
    } else {
      ctx.postEventIfCurrent(ctx.epoch(), Event::make("ev.svc_fail"));
    }
  }
};

// 基于 RosStateBase 的话题发布测试状态类
class TopicPublishRosState : public RosStateBase {
 public:
  // 构造测试状态并创建字符串话题发布器
  TopicPublishRosState(StateId id,
                       const RosNodeInterfaces& interfaces,
                       const std::string& topic_name)
      : RosStateBase(std::move(id), interfaces) {
    pub_ = rclcpp::create_publisher<std_msgs::msg::String>(
        nodeInterfaces(), topic_name, 10);
  }

  // 进入状态时发布 ROS 话题并通过 RosLogger 输出日志
  void onEnter(StateContext& ctx) override {
    ctx.logger().info("RosStateBase entered");
    std_msgs::msg::String msg;
    msg.data = "entered_ok";
    pub_->publish(msg);
  }

 private:
  // 字符串话题发布器共享指针
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
};

// 验证 RosNodeInterfaces 可从普通 rclcpp::Node 构造全部 9 个接口指针（用例 T1-F12-01）
TEST(Tier1_F12_RosAdapters, T1_F12_01_NodeInterfacesFromStandardNode) {
  // 标准 ROS 2 节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t1_f12_01_node");
  // 提取得到的节点接口聚合体
  RosNodeInterfaces ifaces(node);
  EXPECT_NE(ifaces.node_base, nullptr);
  EXPECT_NE(ifaces.node_clock, nullptr);
  EXPECT_NE(ifaces.node_graph, nullptr);
  EXPECT_NE(ifaces.node_logging, nullptr);
  EXPECT_NE(ifaces.node_parameters, nullptr);
  EXPECT_NE(ifaces.node_services, nullptr);
  EXPECT_NE(ifaces.node_timers, nullptr);
  EXPECT_NE(ifaces.node_topics, nullptr);
  EXPECT_NE(ifaces.node_waitables, nullptr);
}

// 验证 RosNodeInterfaces 可从 LifecycleNode 构造全部 9 个接口指针（用例 T1-F12-02）
TEST(Tier1_F12_RosAdapters, T1_F12_02_NodeInterfacesFromLifecycleNode) {
  // 生命周期节点实例
  rclcpp_lifecycle::LifecycleNode::SharedPtr lc_node =
      std::make_shared<rclcpp_lifecycle::LifecycleNode>("t1_f12_02_lc_node");
  // 提取得到的节点接口聚合体
  RosNodeInterfaces ifaces(lc_node);
  EXPECT_NE(ifaces.node_base, nullptr);
  EXPECT_NE(ifaces.node_clock, nullptr);
  EXPECT_NE(ifaces.node_graph, nullptr);
  EXPECT_NE(ifaces.node_logging, nullptr);
  EXPECT_NE(ifaces.node_parameters, nullptr);
  EXPECT_NE(ifaces.node_services, nullptr);
  EXPECT_NE(ifaces.node_timers, nullptr);
  EXPECT_NE(ifaces.node_topics, nullptr);
  EXPECT_NE(ifaces.node_waitables, nullptr);
}

// 验证 RosClock 在系统壁钟模式下单调递增（用例 T1-F12-03）
TEST(Tier1_F12_RosAdapters, T1_F12_03_RosClockWallTime) {
  // 普通节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t1_f12_03_node");
  // ROS 时钟适配器实例
  RosClock clk(node);
  // 起始采样时间点
  const TimePoint t1 = clk.now();
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  // 结束采样时间点
  const TimePoint t2 = clk.now();
  EXPECT_GT(t2, t1);
  EXPECT_GE(t2 - t1, std::chrono::milliseconds(15));
}

// 验证 RosClock 在 use_sim_time=true 模式下受 /clock 话题驱动（用例 T1-F12-04）
TEST(Tier1_F12_RosAdapters, T1_F12_04_RosClockSimTime) {
  // 启用仿真时钟的节点选项
  rclcpp::NodeOptions opts;
  opts.append_parameter_override("use_sim_time", true);
  // 仿真时间节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t1_f12_04_sim_node", opts);
  // /clock 话题发布器
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub =
      node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  // ROS 时钟适配器实例
  RosClock clk(node);

  publishSimClock(clock_pub, 100, 0);
  for (int i = 0; i < 10; ++i) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  // 第一个仿真时间点
  const TimePoint t1 = clk.now();

  publishSimClock(clock_pub, 101, 500000000u);
  for (int i = 0; i < 10; ++i) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  // 第二个仿真时间点
  const TimePoint t2 = clk.now();
  EXPECT_EQ(t2 - t1, std::chrono::milliseconds(1500));
}

// 验证 RosLogger 与 RosStateBase 能在状态机中正常记录日志与发布话题（用例 T1-F12-05）
TEST(Tier1_F12_RosAdapters, T1_F12_05_RosLoggerAndRosStateBase) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t1_f12_05_node");
  // 收到的字符串消息标志
  std::atomic<bool> got_msg{false};
  // 订阅状态内发布的话题
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub =
      node->create_subscription<std_msgs::msg::String>(
          "t1_f12_05_topic", 10,
          [&got_msg](const std_msgs::msg::String::SharedPtr msg) {
            if (msg->data == "entered_ok") {
              got_msg.store(true);
            }
          });

  // 注入 ROS 时钟与日志器的状态机配置
  StateMachineOptions sm_opts;
  sm_opts.clock = std::make_shared<RosClock>(node);
  sm_opts.logger = std::make_shared<RosLogger>(node->get_logger());

  // 状态机构建器实例
  StateMachineBuilder builder(sm_opts);
  builder
      .addState(std::make_shared<TopicPublishRosState>(
          "pub_state", RosNodeInterfaces(node), "t1_f12_05_topic"))
      .setInitialState("pub_state");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int i = 0; i < 20 && !got_msg.load(); ++i) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_TRUE(got_msg.load());
}

// 验证 RosActionState 异步发送目标、接收反馈并成功转移（用例 T1-F13-01）
TEST(Tier1_F13_RosActionServiceStates, T1_F13_01_ActionStateGoalFeedbackResult) {
  // 客户端与服务端所在节点
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t1_f13_01_node");
  // 本地 Fibonacci 动作桩服务端
  StubFibonacciServer stub(node, "t1_f13_01_fib");
  // 测试动作状态共享指针
  std::shared_ptr<FibActionTestState> act_state =
      std::make_shared<FibActionTestState>("act", RosNodeInterfaces(node),
                                           "t1_f13_01_fib");

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addState(act_state)
      .addLambdaState("done", [](LambdaState&) {})
      .addLambdaState("fail", [](LambdaState&) {})
      .setInitialState("act")
      .addTransition("act", "ev.fib_ok", "done")
      .addTransition("act", "ev.fib_fail", "fail");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int i = 0; i < 80 && sm->currentLeafState() != "done"; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(sm->currentLeafState(), "done");
  EXPECT_GE(act_state->feedback_count.load(), 2);
}

// 验证 RosActionState 收到 Graceful 抢占时协同取消动作目标（用例 T1-F13-02）
TEST(Tier1_F13_RosActionServiceStates, T1_F13_02_ActionStateCooperativeCancel) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t1_f13_02_node");
  // 长延迟 Fibonacci 动作桩服务端
  StubFibonacciServer stub(node, "t1_f13_02_fib");
  stub.delay_ms.store(600);
  // 测试动作状态共享指针
  std::shared_ptr<FibActionTestState> act_state =
      std::make_shared<FibActionTestState>("act", RosNodeInterfaces(node),
                                           "t1_f13_02_fib");

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addState(act_state)
      .addLambdaState("other", [](LambdaState&) {})
      .setInitialState("act");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int i = 0; i < 25 && stub.received_goals.load() == 0; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_GE(stub.received_goals.load(), 1);

  // 发起优雅切换触发 async_cancel_goal
  std::future<ErrorCode> sw_fut =
      sm->switchTaskAsync("other", PreemptPolicy::Graceful);
  for (int i = 0; i < 80 && sm->currentLeafState() != "other"; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(sw_fut.get(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "other");
  EXPECT_GE(stub.received_cancels.load(), 1);
}

// 验证 RosServiceState 异步调用 ROS 2 服务并成功转移（用例 T1-F13-03）
TEST(Tier1_F13_RosActionServiceStates, T1_F13_03_ServiceStateAsyncCall) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t1_f13_03_node");
  // 本地 SetBool 服务端桩
  StubSetBoolServer stub(node, "t1_f13_03_srv");
  // 测试服务状态共享指针
  std::shared_ptr<SetBoolServiceTestState> svc_state =
      std::make_shared<SetBoolServiceTestState>("svc", RosNodeInterfaces(node),
                                                "t1_f13_03_srv");

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addState(svc_state)
      .addLambdaState("done", [](LambdaState&) {})
      .addLambdaState("fail", [](LambdaState&) {})
      .setInitialState("svc")
      .addTransition("svc", "ev.svc_ok", "done")
      .addTransition("svc", "ev.svc_fail", "fail");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int i = 0; i < 60 && sm->currentLeafState() != "done"; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(sm->currentLeafState(), "done");
  EXPECT_GE(stub.request_count.load(), 1);
}

// 验证 RosActionState 与 RosServiceState 兼容 LifecycleNode（用例 T1-F13-04）
TEST(Tier1_F13_RosActionServiceStates, T1_F13_04_LifecycleNodeActionAndService) {
  // 生命周期宿主节点与服务端普通节点
  rclcpp_lifecycle::LifecycleNode::SharedPtr lc_node =
      std::make_shared<rclcpp_lifecycle::LifecycleNode>("t1_f13_04_lc");
  rclcpp::Node::SharedPtr srv_node =
      std::make_shared<rclcpp::Node>("t1_f13_04_srv");
  StubFibonacciServer fib_stub(srv_node, "t1_f13_04_fib");
  StubSetBoolServer bool_stub(srv_node, "t1_f13_04_bool");

  // 基于 LifecycleNode 接口构造动作与服务状态
  RosNodeInterfaces lc_ifaces(lc_node);
  std::shared_ptr<FibActionTestState> act_state =
      std::make_shared<FibActionTestState>("act", lc_ifaces, "t1_f13_04_fib");
  std::shared_ptr<SetBoolServiceTestState> svc_state =
      std::make_shared<SetBoolServiceTestState>("svc", lc_ifaces,
                                                "t1_f13_04_bool");

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addState(act_state)
      .addState(svc_state)
      .addLambdaState("done", [](LambdaState&) {})
      .setInitialState("act")
      .addTransition("act", "ev.fib_ok", "svc")
      .addTransition("svc", "ev.svc_ok", "done");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int i = 0; i < 100 && sm->currentLeafState() != "done"; ++i) {
    rclcpp::spin_some(lc_node->get_node_base_interface());
    rclcpp::spin_some(srv_node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(sm->currentLeafState(), "done");
}

// 验证动作服务端返回 ABORTED 时触发失败转移（用例 T1-F13-05）
TEST(Tier1_F13_RosActionServiceStates, T1_F13_05_ActionAbortedResult) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>("t1_f13_05_node");
  // 配置为 ABORTED 的动作服务端桩
  StubFibonacciServer stub(node, "t1_f13_05_fib");
  stub.abort_goals.store(true);

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<FibActionTestState>(
          "act", RosNodeInterfaces(node), "t1_f13_05_fib"))
      .addLambdaState("done", [](LambdaState&) {})
      .addLambdaState("fail", [](LambdaState&) {})
      .setInitialState("act")
      .addTransition("act", "ev.fib_ok", "done")
      .addTransition("act", "ev.fib_fail", "fail");

  // 状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  for (int i = 0; i < 80 && sm->currentLeafState() != "fail"; ++i) {
    rclcpp::spin_some(node);
    sm->tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(sm->currentLeafState(), "fail");
}

// 验证 RosStateMachineBridge ~/status TransientLocal 与 ~/transitions 话题（用例 T1-F14-01）
TEST(Tier1_F14_RosBridge, T1_F14_01_BridgeStatusAndTransitionsTopics) {
  // 桥接宿主节点与客户端观测节点
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("t1_f14_01_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("t1_f14_01_client");

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A")
      .addTransition("A", "ev.go", "B");

  // 挂载桥接器并启动
  RosStateMachineBridge bridge(host, builder.build());
  bridge.start();

  // 使用 MultiThreadedExecutor 运行桥接节点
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

  // 触发状态转移
  rclcpp::Client<easy_sm_msgs::srv::PostEvent>::SharedPtr post_cli =
      client->create_client<easy_sm_msgs::srv::PostEvent>(
          "/t1_f14_01_host/post_event");
  ASSERT_TRUE(post_cli->wait_for_service(std::chrono::seconds(3)));

  // 先订阅 ~/transitions 话题
  std::atomic<bool> got_trans{false};
  rclcpp::Subscription<easy_sm_msgs::msg::TransitionEvent>::SharedPtr tr_sub =
      client->create_subscription<easy_sm_msgs::msg::TransitionEvent>(
          "/t1_f14_01_host/transitions", 10,
          [&got_trans](const easy_sm_msgs::msg::TransitionEvent::SharedPtr ev) {
            if (ev->accepted && ev->from_state == "A" && ev->to_state == "B") {
              got_trans.store(true);
            }
          });

  // 发送事件触发 A -> B
  easy_sm_msgs::srv::PostEvent::Request::SharedPtr req =
      std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
  req->event_id = "ev.go";
  req->priority = easy_sm_msgs::srv::PostEvent::Request::PRIORITY_NORMAL;
  auto post_fut = post_cli->async_send_request(req);
  ASSERT_EQ(post_fut.wait_for(std::chrono::seconds(3)),
            std::future_status::ready);
  EXPECT_TRUE(post_fut.get()->accepted);

  for (int i = 0; i < 60 && !got_trans.load(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_TRUE(got_trans.load());

  // 延迟加入的 TransientLocal 订阅者应立即收到最新状态
  std::atomic<bool> got_latched{false};
  rclcpp::QoS latched_qos(1);
  latched_qos.transient_local().reliable();
  rclcpp::Subscription<easy_sm_msgs::msg::StateMachineStatus>::SharedPtr st_sub =
      client->create_subscription<easy_sm_msgs::msg::StateMachineStatus>(
          "/t1_f14_01_host/status", latched_qos,
          [&got_latched](
              const easy_sm_msgs::msg::StateMachineStatus::SharedPtr st) {
            if (st->running && st->state.leaf_state == "B") {
              got_latched.store(true);
            }
          });

  for (int i = 0; i < 60 && !got_latched.load(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_TRUE(got_latched.load());

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

// 验证 ~/post_event 与 ~/get_status 服务及参数写入黑板摘要（用例 T1-F14-02）
TEST(Tier1_F14_RosBridge, T1_F14_02_PostEventAndGetStatusServices) {
  // 桥接宿主节点与客户端节点
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("t1_f14_02_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("t1_f14_02_client");

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B",
                      [](LambdaState& s) {
                        s.onEnter([](StateContext& ctx) {
                          const Event* trig = ctx.triggerEvent();
                          if (trig != nullptr && trig->payload != nullptr) {
                            int v = trig->payload->getOr<int>("k", 0);
                            ctx.blackboard().setGlobal<int>("k", v);
                          }
                        });
                      })
      .setInitialState("A")
      .addTransition("A", "ev.go", "B");

  // 挂载并启动桥接器
  RosStateMachineBridge bridge(host, builder.build());
  bridge.start();

  // 启动多线程执行器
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

  // 获取服务客户端
  rclcpp::Client<easy_sm_msgs::srv::PostEvent>::SharedPtr post_cli =
      client->create_client<easy_sm_msgs::srv::PostEvent>(
          "/t1_f14_02_host/post_event");
  rclcpp::Client<easy_sm_msgs::srv::GetStatus>::SharedPtr status_cli =
      client->create_client<easy_sm_msgs::srv::GetStatus>(
          "/t1_f14_02_host/get_status");
  ASSERT_TRUE(post_cli->wait_for_service(std::chrono::seconds(3)));
  ASSERT_TRUE(status_cli->wait_for_service(std::chrono::seconds(3)));

  // 发送携带 int 参数的 PostEvent 请求
  easy_sm_msgs::srv::PostEvent::Request::SharedPtr post_req =
      std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
  post_req->event_id = "ev.go";
  post_req->priority = easy_sm_msgs::srv::PostEvent::Request::PRIORITY_NORMAL;
  easy_sm_msgs::msg::KeyValue kv;
  kv.key = "k";
  kv.value = "7";
  kv.type_hint = "int";
  post_req->params.push_back(kv);

  auto post_resp = post_cli->async_send_request(post_req).get();
  EXPECT_TRUE(post_resp->accepted);
  EXPECT_EQ(post_resp->error_code, 0);

  // 等待转移完成并查询 GetStatus
  std::string leaf;
  std::vector<easy_sm_msgs::msg::KeyValue> summary;
  for (int i = 0; i < 40; ++i) {
    easy_sm_msgs::srv::GetStatus::Request::SharedPtr st_req =
        std::make_shared<easy_sm_msgs::srv::GetStatus::Request>();
    st_req->include_blackboard = true;
    auto st_resp = status_cli->async_send_request(st_req).get();
    leaf = st_resp->status.state.leaf_state;
    summary = st_resp->blackboard_summary;
    if (leaf == "B") {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  EXPECT_EQ(leaf, "B");
  bool found_k = false;
  for (const auto& item : summary) {
    if (item.key == "k" && item.value == "7") {
      found_k = true;
    }
  }
  EXPECT_TRUE(found_k);

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

// 验证 ~/switch_task 与 ~/list_states 服务响应（用例 T1-F14-03）
TEST(Tier1_F14_RosBridge, T1_F14_03_SwitchTaskAndListStatesServices) {
  // 桥接宿主节点与客户端节点
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("t1_f14_03_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("t1_f14_03_client");

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A")
      .addTransition("A", "ev.next", "B");

  // 挂载并启动桥接器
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

  rclcpp::Client<easy_sm_msgs::srv::SwitchTask>::SharedPtr sw_cli =
      client->create_client<easy_sm_msgs::srv::SwitchTask>(
          "/t1_f14_03_host/switch_task");
  rclcpp::Client<easy_sm_msgs::srv::ListStates>::SharedPtr ls_cli =
      client->create_client<easy_sm_msgs::srv::ListStates>(
          "/t1_f14_03_host/list_states");
  ASSERT_TRUE(sw_cli->wait_for_service(std::chrono::seconds(3)));
  ASSERT_TRUE(ls_cli->wait_for_service(std::chrono::seconds(3)));

  // 调用 SwitchTask 切换至 B
  easy_sm_msgs::srv::SwitchTask::Request::SharedPtr sw_req =
      std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
  sw_req->target_state = "B";
  sw_req->preempt_policy =
      easy_sm_msgs::srv::SwitchTask::Request::PREEMPT_GRACEFUL;
  sw_req->reason = "t1";
  auto sw_resp = sw_cli->async_send_request(sw_req).get();
  EXPECT_TRUE(sw_resp->accepted);
  EXPECT_EQ(sw_resp->previous_state, "A");
  EXPECT_EQ(sw_resp->error_code, 0);

  // 查询 Mermaid 与 DOT 状态图
  easy_sm_msgs::srv::ListStates::Request::SharedPtr m_req =
      std::make_shared<easy_sm_msgs::srv::ListStates::Request>();
  m_req->graph_format = "mermaid";
  auto m_resp = ls_cli->async_send_request(m_req).get();
  EXPECT_EQ(m_resp->states.size(), 2u);
  EXPECT_NE(m_resp->graph_text.find("stateDiagram-v2"), std::string::npos);

  easy_sm_msgs::srv::ListStates::Request::SharedPtr d_req =
      std::make_shared<easy_sm_msgs::srv::ListStates::Request>();
  d_req->graph_format = "dot";
  auto d_resp = ls_cli->async_send_request(d_req).get();
  EXPECT_NE(d_resp->graph_text.find("digraph"), std::string::npos);

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

// 验证 ~/execute_task Action 接口执行任务、反馈与成功返回（用例 T1-F14-04）
TEST(Tier1_F14_RosBridge, T1_F14_04_ExecuteTaskActionServer) {
  // 桥接宿主节点与客户端节点
  rclcpp::Node::SharedPtr host =
      std::make_shared<rclcpp::Node>("t1_f14_04_host");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("t1_f14_04_client");

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("task_a",
                      [](LambdaState& s) {
                        s.onUpdate([](StateContext&, Duration) {
                          return UpdateResult::Succeeded;
                        });
                      })
      .addLambdaState("done", [](LambdaState&) {})
      .setInitialState("idle")
      .onDone("task_a", "done");

  // 挂载并启动桥接器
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

  // 创建 ExecuteTask 动作客户端
  rclcpp_action::Client<easy_sm_msgs::action::ExecuteTask>::SharedPtr act_cli =
      rclcpp_action::create_client<easy_sm_msgs::action::ExecuteTask>(
          client, "/t1_f14_04_host/execute_task");
  ASSERT_TRUE(act_cli->wait_for_action_server(std::chrono::seconds(3)));

  // 记录收到的反馈状态
  std::atomic<int> fb_hits{0};
  rclcpp_action::Client<easy_sm_msgs::action::ExecuteTask>::SendGoalOptions
      send_opts;
  send_opts.feedback_callback =
      [&fb_hits](
          rclcpp_action::ClientGoalHandle<
              easy_sm_msgs::action::ExecuteTask>::SharedPtr,
          const std::shared_ptr<
              const easy_sm_msgs::action::ExecuteTask::Feedback>&) {
        fb_hits.fetch_add(1);
      };

  easy_sm_msgs::action::ExecuteTask::Goal goal;
  goal.target_state = "task_a";
  goal.timeout_sec = 5.0f;

  auto gh_fut = act_cli->async_send_goal(goal, send_opts);
  ASSERT_EQ(gh_fut.wait_for(std::chrono::seconds(3)), std::future_status::ready);
  auto gh = gh_fut.get();
  ASSERT_NE(gh, nullptr);

  auto res_fut = act_cli->async_get_result(gh);
  ASSERT_EQ(res_fut.wait_for(std::chrono::seconds(3)),
            std::future_status::ready);
  auto wrapped_res = res_fut.get();
  EXPECT_EQ(wrapped_res.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(wrapped_res.result->success);
  EXPECT_EQ(wrapped_res.result->error_code, 0);

  spinning.store(false);
  spin_thread.join();
  bridge.stop();
}

// 验证 LifecycleNode 桥接生命周期映射 activate/deactivate/cleanup（用例 T1-F14-05 C++侧）
TEST(Tier1_F14_RosBridge, T1_F14_05_LifecycleBridgeMapping) {
  // 生命周期宿主节点与客户端节点
  rclcpp_lifecycle::LifecycleNode::SharedPtr lc_node =
      std::make_shared<rclcpp_lifecycle::LifecycleNode>("t1_f14_05_lc");
  rclcpp::Node::SharedPtr client =
      std::make_shared<rclcpp::Node>("t1_f14_05_client");

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("work", [](LambdaState&) {})
      .setInitialState("idle")
      .addTransition("idle", "ev.work", "work");

  // 将桥接器挂载到 LifecycleNode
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

  rclcpp::Client<easy_sm_msgs::srv::GetStatus>::SharedPtr status_cli =
      client->create_client<easy_sm_msgs::srv::GetStatus>(
          "/t1_f14_05_lc/get_status");

  // 触发 configure -> activate
  lc_node->configure();
  lc_node->activate();
  ASSERT_TRUE(status_cli->wait_for_service(std::chrono::seconds(3)));

  easy_sm_msgs::srv::GetStatus::Request::SharedPtr st_req =
      std::make_shared<easy_sm_msgs::srv::GetStatus::Request>();
  auto st_active = status_cli->async_send_request(st_req).get();
  EXPECT_TRUE(st_active->status.running);

  // 触发 deactivate -> cleanup
  lc_node->deactivate();
  auto st_deact = status_cli->async_send_request(st_req).get();
  EXPECT_FALSE(st_deact->status.running);
  lc_node->cleanup();

  spinning.store(false);
  spin_thread.join();
}

}  // 结束匿名命名空间
