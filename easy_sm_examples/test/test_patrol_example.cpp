#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "easy_sm/core/types.hpp"
#include "easy_sm/core/visualizer.hpp"
#include "easy_sm_examples/nav2_stub_server.hpp"
#include "easy_sm_examples/patrol_machine.hpp"
#include "easy_sm_msgs/srv/get_status.hpp"
#include "easy_sm_msgs/srv/list_states.hpp"
#include "easy_sm_msgs/srv/post_event.hpp"
#include "easy_sm_msgs/srv/switch_task.hpp"
#include "easy_sm_ros/ros_bridge.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {

// 生成包含进程号与递增计数器的唯一 ROS 命名标识，防止重复测试冲突
std::string uniqueName(const std::string& prefix) {
  // 全局单调递增序号原子计数器
  static std::atomic<std::uint64_t> seq_counter{1};
  // 当前测试进程号
  const pid_t pid = ::getpid();
  // 本次分配的唯一序号
  const std::uint64_t seq = seq_counter.fetch_add(1);
  return prefix + "_" + std::to_string(pid) + "_" + std::to_string(seq);
}

// 在指定超时内轮询等待谓词条件成立
template <
    // 布尔谓词可调用对象类型
    typename PredicateFn>
bool waitForCondition(
    PredicateFn pred,
    std::chrono::milliseconds timeout_ms = std::chrono::milliseconds(5000)) {
  // 计算等待截止时间点
  const std::chrono::steady_clock::time_point deadline =
      std::chrono::steady_clock::now() + timeout_ms;
  while (std::chrono::steady_clock::now() < deadline) {
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return pred();
}

// 全局 ROS 2 测试环境守护类，负责设置本地发现并初始化及关闭 rclcpp
class RosGlobalEnv : public ::testing::Environment {
 public:
  // 在所有测试开始前设置默认本地隔离域并初始化 rclcpp
  void SetUp() override {
    // 仅当外部未指定 ROS_DOMAIN_ID 时设置默认域 84
    ::setenv("ROS_DOMAIN_ID", "84", 0);
    ::setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 0);
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  // 在所有测试结束后安全关闭 rclcpp
  void TearDown() override {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

// 多线程执行器 RAII 守护类，后台自旋并在析构时安全取消与汇合线程
class MultiThreadExecGuard {
 public:
  // 默认构造函数
  MultiThreadExecGuard() = default;

  // 禁用拷贝构造函数
  MultiThreadExecGuard(const MultiThreadExecGuard&) = delete;

  // 禁用拷贝赋值运算符
  MultiThreadExecGuard& operator=(const MultiThreadExecGuard&) = delete;

  // 析构函数，停止执行器并汇合线程
  ~MultiThreadExecGuard() { stop(); }

  // 向执行器添加 ROS 2 节点
  void addNode(const rclcpp::Node::SharedPtr& node) { exec_.add_node(node); }

  // 启动后台多线程自旋并等待进入就绪态
  void start() {
    if (started_.exchange(true)) {
      return;
    }
    spin_thread_ = std::thread([this]() { exec_.spin(); });
    // 等待执行器进入自旋状态的超时时间点
    const std::chrono::steady_clock::time_point deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
    while (!exec_.is_spinning() &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }

  // 取消执行器运行并汇合工作线程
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

  // 标记自旋线程是否已经启动
  std::atomic<bool> started_{false};

  // 运行执行器自旋的后台线程
  std::thread spin_thread_;
};

// 同步调用 ROS 2 服务并等待响应就绪
template <
    // ROS 2 服务类型
    typename SrvT>
typename SrvT::Response::SharedPtr callServiceSync(
    const typename rclcpp::Client<SrvT>::SharedPtr& client,
    const typename SrvT::Request::SharedPtr& req,
    std::chrono::milliseconds timeout_ms = std::chrono::milliseconds(4000)) {
  if (!client->wait_for_service(timeout_ms)) {
    return nullptr;
  }
  // 异步发送请求并等待结果就绪
  auto fut = client->async_send_request(req);
  if (fut.wait_for(timeout_ms) != std::future_status::ready) {
    return nullptr;
  }
  return fut.get();
}

}  // 结束匿名命名空间

// 测试 1：验证 Nav2 NavigateToPose 反馈遥测与多航点巡检闭环推进
TEST(PatrolExampleTest, PatrolNav2FeedbackAndWaypointLoop) {
  // 创建隔离命名的宿主节点与桩服务端节点
  auto host_node = std::make_shared<rclcpp::Node>(uniqueName("patrol_host"));
  auto stub_node = std::make_shared<rclcpp::Node>(uniqueName("nav2_stub"));
  // 隔离命名的 NavigateToPose 动作名
  const std::string action_name = uniqueName("navigate_to_pose");

  // 创建并配置快速 Nav2 桩服务端
  auto nav_stub = std::make_unique<easy_sm::examples::Nav2StubServer>(
      stub_node, action_name);
  nav_stub->step_delay_ms.store(15);
  nav_stub->total_steps.store(3);

  // 构建 3 航点巡检状态机
  easy_sm::examples::PatrolMachineConfig cfg;
  cfg.machine_name = uniqueName("patrol_loop");
  cfg.nav2_action_name = action_name;
  cfg.inspect_ticks = 1;
  easy_sm::examples::PatrolMachineHandles handles;
  std::shared_ptr<easy_sm::core::StateMachine> sm =
      easy_sm::examples::buildPatrolStateMachine(
          easy_sm::ros::RosNodeInterfaces(host_node), cfg, &handles);
  ASSERT_NE(sm, nullptr);

  // 启动桥接器与多线程执行器
  easy_sm::ros::BridgeOptions bridge_opts;
  bridge_opts.tick_rate_hz = 50.0;
  bridge_opts.status_publish_rate_hz = 10.0;
  easy_sm::ros::RosStateMachineBridge bridge(host_node, sm, bridge_opts);

  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(host_node);
  exec_guard.addNode(stub_node);
  exec_guard.start();

  ASSERT_TRUE(handles.move_state->actionClient()->wait_for_action_server(
      std::chrono::seconds(5)));
  ASSERT_EQ(bridge.start(), easy_sm::core::ErrorCode::Ok);
  ASSERT_EQ(sm->currentLeafState(), "idle");

  ASSERT_EQ(sm->postEvent("ev.start_patrol"), easy_sm::core::ErrorCode::Ok);

  // 等待至少完成 1 圈（3 个航点）巡检闭环
  ASSERT_TRUE(waitForCondition(
      [&]() {
        return sm->blackboard()->getOr<int>("patrol_laps", 0) >= 1 &&
               handles.move_state->feedbackCount() >= 6 &&
               handles.inspect_state->completedCount() >= 3;
      },
      std::chrono::milliseconds(8000)));

  EXPECT_GE(nav_stub->succeeded_goals.load(), 3);
  EXPECT_EQ(sm->blackboard()->getOr<int>("waypoint_count", 0), 3);

  (void)bridge.stop();
  exec_guard.stop();
  nav_stub->stop();
}

// 测试 2：验证在 inspecting 与 moving 两个不同叶子态低电量充电后均通过 HistoryMode::Deep 精确恢复
TEST(PatrolExampleTest, PatrolDeepHistoryChargingResumeFromInspectingAndMoving) {
  // 创建隔离命名的宿主节点与桩服务端节点
  auto host_node = std::make_shared<rclcpp::Node>(uniqueName("patrol_host"));
  auto stub_node = std::make_shared<rclcpp::Node>(uniqueName("nav2_stub"));
  // 隔离命名的 NavigateToPose 动作名
  const std::string action_name = uniqueName("navigate_to_pose");

  auto nav_stub = std::make_unique<easy_sm::examples::Nav2StubServer>(
      stub_node, action_name);
  nav_stub->step_delay_ms.store(15);
  nav_stub->total_steps.store(3);

  easy_sm::examples::PatrolMachineConfig cfg;
  cfg.machine_name = uniqueName("patrol_deep");
  cfg.nav2_action_name = action_name;
  cfg.inspect_ticks = 2;
  easy_sm::examples::PatrolMachineHandles handles;
  std::shared_ptr<easy_sm::core::StateMachine> sm =
      easy_sm::examples::buildPatrolStateMachine(
          easy_sm::ros::RosNodeInterfaces(host_node), cfg, &handles);
  ASSERT_NE(sm, nullptr);

  easy_sm::ros::BridgeOptions bridge_opts;
  bridge_opts.tick_rate_hz = 50.0;
  bridge_opts.status_publish_rate_hz = 10.0;
  easy_sm::ros::RosStateMachineBridge bridge(host_node, sm, bridge_opts);

  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(host_node);
  exec_guard.addNode(stub_node);
  exec_guard.start();

  ASSERT_TRUE(handles.move_state->actionClient()->wait_for_action_server(
      std::chrono::seconds(5)));
  ASSERT_EQ(bridge.start(), easy_sm::core::ErrorCode::Ok);

  // 场景 A：卡住 inspect_state，在 operational/patrol/inspecting 中低电量充电并深历史恢复
  handles.inspect_state->setHoldInspect(true);
  ASSERT_EQ(sm->postEvent("ev.start_patrol"), easy_sm::core::ErrorCode::Ok);
  ASSERT_TRUE(waitForCondition([&]() {
    return sm->currentLeafState() == "operational/patrol/inspecting";
  }));

  ASSERT_EQ(sm->postEvent("ev.low_battery", easy_sm::core::EventPriority::High),
            easy_sm::core::ErrorCode::Ok);
  ASSERT_TRUE(waitForCondition(
      [&]() { return sm->currentLeafState() == "charging"; }));

  ASSERT_EQ(sm->postEvent("ev.charged"), easy_sm::core::ErrorCode::Ok);
  ASSERT_TRUE(waitForCondition([&]() {
    return sm->currentLeafState() == "operational/patrol/inspecting";
  }));
  // 校验 Deep History 直接恢复到 inspecting，未重新进入 moving 发送新目标
  EXPECT_EQ(handles.move_state->goalCount(), 1);
  EXPECT_EQ(nav_stub->received_goals.load(), 1);

  // 场景 B：放行 inspect，进入第 2 航点 moving 后低电量抢占取消 Nav2 目标，再深历史恢复 moving
  nav_stub->hold_until_released.store(true);
  // 记录释放巡检前已受理的目标总数
  const int goals_before_move = nav_stub->received_goals.load();
  handles.inspect_state->setHoldInspect(false);
  ASSERT_TRUE(waitForCondition([&]() {
    return sm->currentLeafState() == "operational/patrol/moving" &&
           nav_stub->received_goals.load() > goals_before_move;
  }));

  ASSERT_EQ(sm->postEvent("ev.low_battery", easy_sm::core::EventPriority::High),
            easy_sm::core::ErrorCode::Ok);
  ASSERT_TRUE(waitForCondition([&]() {
    return sm->currentLeafState() == "charging" &&
           nav_stub->received_cancels.load() >= 1 &&
           nav_stub->canceled_goals.load() >= 1;
  }));

  nav_stub->hold_until_released.store(false);
  // 记录恢复前已成功的目标数量
  const int succeeded_before_resume = nav_stub->succeeded_goals.load();
  ASSERT_EQ(sm->postEvent("ev.charged"), easy_sm::core::ErrorCode::Ok);
  ASSERT_TRUE(waitForCondition([&]() {
    return sm->currentLeafState() == "operational/patrol/moving" ||
           nav_stub->succeeded_goals.load() > succeeded_before_resume;
  }));
  ASSERT_TRUE(waitForCondition([&]() {
    return nav_stub->succeeded_goals.load() > succeeded_before_resume;
  }));

  (void)bridge.stop();
  exec_guard.stop();
  nav_stub->stop();
}

// 测试 3：验证 EventPriority::Critical ev.estop 立即抢占并利用 ExecutionEpoch 隔离过期 Nav2 回调
TEST(PatrolExampleTest, PatrolEstopCriticalPreemptsNav2AndIsolatesStaleCallback) {
  // 创建隔离命名的宿主节点与桩服务端节点
  auto host_node = std::make_shared<rclcpp::Node>(uniqueName("patrol_host"));
  auto stub_node = std::make_shared<rclcpp::Node>(uniqueName("nav2_stub"));
  // 隔离命名的 NavigateToPose 动作名
  const std::string action_name = uniqueName("navigate_to_pose");

  auto nav_stub = std::make_unique<easy_sm::examples::Nav2StubServer>(
      stub_node, action_name);
  nav_stub->hold_until_released.store(true);
  nav_stub->ignore_cancel.store(true);
  nav_stub->delayed_succeed_after_cancel.store(true);

  easy_sm::examples::PatrolMachineConfig cfg;
  cfg.machine_name = uniqueName("patrol_estop");
  cfg.nav2_action_name = action_name;
  easy_sm::examples::PatrolMachineHandles handles;
  std::shared_ptr<easy_sm::core::StateMachine> sm =
      easy_sm::examples::buildPatrolStateMachine(
          easy_sm::ros::RosNodeInterfaces(host_node), cfg, &handles);
  ASSERT_NE(sm, nullptr);

  easy_sm::ros::BridgeOptions bridge_opts;
  bridge_opts.tick_rate_hz = 50.0;
  bridge_opts.status_publish_rate_hz = 10.0;
  easy_sm::ros::RosStateMachineBridge bridge(host_node, sm, bridge_opts);

  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(host_node);
  exec_guard.addNode(stub_node);
  exec_guard.start();

  ASSERT_TRUE(handles.move_state->actionClient()->wait_for_action_server(
      std::chrono::seconds(5)));
  ASSERT_EQ(bridge.start(), easy_sm::core::ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.start_patrol"), easy_sm::core::ErrorCode::Ok);

  ASSERT_TRUE(waitForCondition([&]() {
    return sm->currentLeafState() == "operational/patrol/moving" &&
           nav_stub->received_goals.load() >= 1;
  }));

  // 投递 Critical 急停事件：即使 Nav2 拒绝取消也应立即强制切入 estop
  ASSERT_EQ(
      sm->postEvent("ev.estop", easy_sm::core::EventPriority::Critical),
      easy_sm::core::ErrorCode::Ok);
  ASSERT_TRUE(waitForCondition(
      [&]() { return sm->currentLeafState() == "estop"; }));
  EXPECT_EQ(sm->blackboard()->getOr<std::string>("estop_reason", ""),
            "critical_estop");

  // 放行桩服务端，使其发出过期 SUCCEEDED 结果并验证不会污染 estop 状态
  nav_stub->release();
  ASSERT_TRUE(waitForCondition(
      [&]() { return nav_stub->succeeded_goals.load() >= 1; }));
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_EQ(sm->currentLeafState(), "estop");

  // 复位应回到 idle
  ASSERT_EQ(sm->postEvent("ev.reset"), easy_sm::core::ErrorCode::Ok);
  ASSERT_TRUE(
      waitForCondition([&]() { return sm->currentLeafState() == "idle"; }));

  (void)bridge.stop();
  exec_guard.stop();
  nav_stub->stop();
}

// 测试 4：验证 Nav2 ABORTED 恢复重试及服务端缺失时重试耗尽安全回退 idle
TEST(PatrolExampleTest, PatrolAbortedAndMissingServerOnFailRecoveryAndExhaustion) {
  // 创建隔离命名的宿主节点与桩服务端节点
  auto host_node = std::make_shared<rclcpp::Node>(uniqueName("patrol_host"));
  auto stub_node = std::make_shared<rclcpp::Node>(uniqueName("nav2_stub"));
  // 隔离命名的 NavigateToPose 动作名
  const std::string action_name = uniqueName("navigate_to_pose");

  easy_sm::examples::PatrolMachineConfig cfg;
  cfg.machine_name = uniqueName("patrol_recovery");
  cfg.nav2_action_name = action_name;
  cfg.inspect_ticks = 1;
  cfg.recovery_ticks = 1;
  cfg.max_recovery_retries = 1;
  easy_sm::examples::PatrolMachineHandles handles;
  std::shared_ptr<easy_sm::core::StateMachine> sm =
      easy_sm::examples::buildPatrolStateMachine(
          easy_sm::ros::RosNodeInterfaces(host_node), cfg, &handles);
  ASSERT_NE(sm, nullptr);

  easy_sm::ros::BridgeOptions bridge_opts;
  bridge_opts.tick_rate_hz = 50.0;
  bridge_opts.status_publish_rate_hz = 10.0;
  easy_sm::ros::RosStateMachineBridge bridge(host_node, sm, bridge_opts);

  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(host_node);
  exec_guard.addNode(stub_node);
  exec_guard.start();

  ASSERT_EQ(bridge.start(), easy_sm::core::ErrorCode::Ok);

  // 场景 A：无 Nav2 服务端时应触发 onServerUnavailable -> onFail -> recovery 并重试耗尽回到 idle
  ASSERT_EQ(sm->postEvent("ev.start_patrol"), easy_sm::core::ErrorCode::Ok);
  ASSERT_TRUE(waitForCondition([&]() {
    return handles.move_state->unavailableCount() >= 2 &&
           handles.recovery_state->enterCount() >= 2 &&
           sm->currentLeafState() == "idle";
  }));
  EXPECT_EQ(sm->blackboard()->getOr<std::string>("last_nav_status", ""),
            "server_unavailable");

  // 场景 B：启动 Nav2StubServer 并注入一次 ABORTED，验证恢复后重试成功
  auto nav_stub = std::make_unique<easy_sm::examples::Nav2StubServer>(
      stub_node, action_name);
  nav_stub->step_delay_ms.store(15);
  nav_stub->total_steps.store(2);
  nav_stub->abort_next_goal.store(true);
  ASSERT_TRUE(handles.move_state->actionClient()->wait_for_action_server(
      std::chrono::seconds(5)));

  ASSERT_EQ(sm->postEvent("ev.start_patrol"), easy_sm::core::ErrorCode::Ok);
  ASSERT_TRUE(waitForCondition([&]() {
    return nav_stub->aborted_goals.load() >= 1 &&
           nav_stub->succeeded_goals.load() >= 1 &&
           handles.inspect_state->completedCount() >= 1;
  }));

  (void)bridge.stop();
  exec_guard.stop();
  nav_stub->stop();
}

// 测试 5：验证 RosStateMachineBridge 服务接口（get_status/list_states/switch_task/post_event）与快速清理
TEST(PatrolExampleTest, PatrolBridgeServicesAndCleanTeardown) {
  // 创建宿主节点、桩节点与独立客户端节点
  auto host_node = std::make_shared<rclcpp::Node>(uniqueName("patrol_host"));
  auto stub_node = std::make_shared<rclcpp::Node>(uniqueName("nav2_stub"));
  auto client_node = std::make_shared<rclcpp::Node>(uniqueName("patrol_cli"));
  // 隔离命名的 NavigateToPose 动作名
  const std::string action_name = uniqueName("navigate_to_pose");

  auto nav_stub = std::make_unique<easy_sm::examples::Nav2StubServer>(
      stub_node, action_name);
  nav_stub->hold_until_released.store(true);

  easy_sm::examples::PatrolMachineConfig cfg;
  cfg.machine_name = uniqueName("patrol_bridge");
  cfg.nav2_action_name = action_name;
  easy_sm::examples::PatrolMachineHandles handles;
  std::shared_ptr<easy_sm::core::StateMachine> sm =
      easy_sm::examples::buildPatrolStateMachine(
          easy_sm::ros::RosNodeInterfaces(host_node), cfg, &handles);
  ASSERT_NE(sm, nullptr);

  easy_sm::ros::BridgeOptions bridge_opts;
  bridge_opts.tick_rate_hz = 40.0;
  bridge_opts.status_publish_rate_hz = 10.0;
  easy_sm::ros::RosStateMachineBridge bridge(host_node, sm, bridge_opts);

  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(host_node);
  exec_guard.addNode(stub_node);
  exec_guard.addNode(client_node);
  exec_guard.start();

  ASSERT_TRUE(handles.move_state->actionClient()->wait_for_action_server(
      std::chrono::seconds(5)));
  ASSERT_EQ(bridge.start(), easy_sm::core::ErrorCode::Ok);

  // 宿主机桥接服务完全限定名前缀
  const std::string ns_prefix = host_node->get_fully_qualified_name();
  auto get_status_cli =
      client_node->create_client<easy_sm_msgs::srv::GetStatus>(ns_prefix +
                                                               "/get_status");
  auto list_states_cli =
      client_node->create_client<easy_sm_msgs::srv::ListStates>(ns_prefix +
                                                                "/list_states");
  auto post_event_cli =
      client_node->create_client<easy_sm_msgs::srv::PostEvent>(ns_prefix +
                                                               "/post_event");
  auto switch_task_cli =
      client_node->create_client<easy_sm_msgs::srv::SwitchTask>(ns_prefix +
                                                                "/switch_task");

  // 1) 调用 ~/list_states 验证 3 层 HSM 状态与 Mermaid 图导出
  auto list_req = std::make_shared<easy_sm_msgs::srv::ListStates::Request>();
  list_req->graph_format = "mermaid";
  auto list_resp =
      callServiceSync<easy_sm_msgs::srv::ListStates>(list_states_cli, list_req);
  ASSERT_NE(list_resp, nullptr);
  EXPECT_GE(list_resp->states.size(), 8U);
  EXPECT_NE(list_resp->graph_text.find("operational/patrol/moving"),
            std::string::npos);
  EXPECT_NE(list_resp->graph_text.find("estop"), std::string::npos);

  // 2) 调用 ~/post_event 启动巡检进入 moving
  auto post_req = std::make_shared<easy_sm_msgs::srv::PostEvent::Request>();
  post_req->event_id = "ev.start_patrol";
  post_req->priority = easy_sm_msgs::srv::PostEvent::Request::PRIORITY_NORMAL;
  auto post_resp =
      callServiceSync<easy_sm_msgs::srv::PostEvent>(post_event_cli, post_req);
  ASSERT_NE(post_resp, nullptr);
  EXPECT_TRUE(post_resp->accepted);
  ASSERT_TRUE(waitForCondition([&]() {
    return sm->currentLeafState() == "operational/patrol/moving" &&
           nav_stub->received_goals.load() >= 1;
  }));

  // 3) 调用 ~/get_status 检查实时状态快照与黑板摘要
  auto status_req = std::make_shared<easy_sm_msgs::srv::GetStatus::Request>();
  status_req->include_blackboard = true;
  auto status_resp = callServiceSync<easy_sm_msgs::srv::GetStatus>(
      get_status_cli, status_req);
  ASSERT_NE(status_resp, nullptr);
  EXPECT_TRUE(status_resp->status.running);
  EXPECT_EQ(status_resp->status.state.leaf_state, "operational/patrol/moving");
  EXPECT_FALSE(status_resp->blackboard_summary.empty());

  // 4) 调用 ~/switch_task 优雅抢占切换到 charging（应自动取消 Nav2 目标）
  auto switch_req = std::make_shared<easy_sm_msgs::srv::SwitchTask::Request>();
  switch_req->target_state = "charging";
  switch_req->preempt_policy =
      easy_sm_msgs::srv::SwitchTask::Request::PREEMPT_GRACEFUL;
  switch_req->reason = "bridge_switch_test";
  auto switch_resp = callServiceSync<easy_sm_msgs::srv::SwitchTask>(
      switch_task_cli, switch_req);
  ASSERT_NE(switch_resp, nullptr);
  EXPECT_TRUE(switch_resp->accepted);
  EXPECT_EQ(sm->currentLeafState(), "charging");
  EXPECT_GE(nav_stub->canceled_goals.load(), 1);

  // 验证快速无阻塞清理退出
  const std::chrono::steady_clock::time_point t0 =
      std::chrono::steady_clock::now();
  (void)bridge.stop();
  exec_guard.stop();
  nav_stub->stop();
  // 计算全部组件停止销毁耗时（毫秒）
  const std::int64_t elapsed_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - t0)
          .count();
  EXPECT_LT(elapsed_ms, 2000);
}

// 测试 6：验证 nav_timeout 超时恢复耗尽、Nav2 拒绝目标、负航点钳位与急停保留充电电量
TEST(PatrolExampleTest,
     PatrolNavTimeoutRecoveryExhaustionRejectGoalAndNegativeWaypoint) {
  // 创建隔离命名的宿主节点与桩服务端节点
  auto host_node = std::make_shared<rclcpp::Node>(uniqueName("patrol_host"));
  auto stub_node = std::make_shared<rclcpp::Node>(uniqueName("nav2_stub"));
  // 隔离命名的 NavigateToPose 动作名
  const std::string action_name = uniqueName("navigate_to_pose");

  auto nav_stub = std::make_unique<easy_sm::examples::Nav2StubServer>(
      stub_node, action_name);
  nav_stub->hold_until_released.store(true);

  easy_sm::examples::PatrolMachineConfig cfg;
  cfg.machine_name = uniqueName("patrol_to");
  cfg.nav2_action_name = action_name;
  cfg.nav_timeout = std::chrono::milliseconds(140);
  cfg.nav_preempt_timeout = std::chrono::milliseconds(200);
  cfg.recovery_ticks = 2;
  cfg.max_recovery_retries = 1;
  easy_sm::examples::PatrolMachineHandles handles;
  std::shared_ptr<easy_sm::core::StateMachine> sm =
      easy_sm::examples::buildPatrolStateMachine(
          easy_sm::ros::RosNodeInterfaces(host_node), cfg, &handles);
  ASSERT_NE(sm, nullptr);

  easy_sm::ros::BridgeOptions bridge_opts;
  bridge_opts.tick_rate_hz = 50.0;
  bridge_opts.status_publish_rate_hz = 0.0;
  easy_sm::ros::RosStateMachineBridge bridge(host_node, sm, bridge_opts);

  MultiThreadExecGuard exec_guard;
  exec_guard.addNode(host_node);
  exec_guard.addNode(stub_node);
  exec_guard.start();

  ASSERT_TRUE(handles.move_state->actionClient()->wait_for_action_server(
      std::chrono::seconds(5)));
  ASSERT_EQ(bridge.start(), easy_sm::core::ErrorCode::Ok);

  // 预置负航点索引，验证 NavigateToPoseState 钳位到 0 号航点
  sm->blackboard()->set<int>("waypoint_idx", -5);
  ASSERT_EQ(sm->postEvent("ev.start_patrol"), easy_sm::core::ErrorCode::Ok);

  // nav_timeout 触发两次（max_recovery_retries=1，recovery_ticks=2）后重试耗尽回退 idle
  ASSERT_TRUE(waitForCondition(
      [&]() {
        return handles.recovery_state->enterCount() >= 2 &&
               sm->currentLeafState() == "idle";
      },
      std::chrono::milliseconds(6000)));
  EXPECT_GE(nav_stub->canceled_goals.load(), 1);
  EXPECT_DOUBLE_EQ(
      nav_stub->last_goal_x.load(),
      easy_sm::examples::NavigateToPoseState::defaultWaypoints()[0].x);

  // 验证 Nav2 目标被服务端拒绝时触发 onGoalRejected 并切入 recovery
  nav_stub->reject_next_goal.store(true);
  nav_stub->hold_until_released.store(false);
  nav_stub->step_delay_ms.store(15);
  nav_stub->total_steps.store(2);
  // 拒绝前记录已进入恢复状态的次数
  const int rec_before = handles.recovery_state->enterCount();
  ASSERT_EQ(sm->postEvent("ev.start_patrol"), easy_sm::core::ErrorCode::Ok);
  ASSERT_TRUE(waitForCondition([&]() {
    return handles.move_state->rejectedCount() >= 1 &&
           handles.recovery_state->enterCount() > rec_before &&
           nav_stub->succeeded_goals.load() >= 1;
  }));

  // 验证充电中途收到 ev.estop 时保留当前未满电量，仅在 ev.charged 正常充满时置 100
  sm->blackboard()->set<double>("battery_pct", 25.0);
  ASSERT_EQ(sm->postEvent("ev.low_battery", easy_sm::core::EventPriority::High),
            easy_sm::core::ErrorCode::Ok);
  ASSERT_TRUE(waitForCondition(
      [&]() { return sm->currentLeafState() == "charging"; }));
  ASSERT_EQ(sm->postEvent("ev.estop", easy_sm::core::EventPriority::Critical),
            easy_sm::core::ErrorCode::Ok);
  ASSERT_TRUE(
      waitForCondition([&]() { return sm->currentLeafState() == "estop"; }));
  EXPECT_LT(sm->blackboard()->getOr<double>("battery_pct", 100.0), 100.0);
  EXPECT_FALSE(sm->blackboard()->getOr<bool>("is_charging", true));

  ASSERT_EQ(sm->postEvent("ev.reset"), easy_sm::core::ErrorCode::Ok);
  ASSERT_TRUE(
      waitForCondition([&]() { return sm->currentLeafState() == "idle"; }));

  (void)bridge.stop();
  exec_guard.stop();
  nav_stub->stop();
}

// 注册全局 ROS 2 测试环境并运行全部集成测试
int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  ::testing::AddGlobalTestEnvironment(new RosGlobalEnv());
  return RUN_ALL_TESTS();
}
