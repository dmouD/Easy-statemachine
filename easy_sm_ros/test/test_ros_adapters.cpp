#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/state_machine.hpp"
#include "easy_sm_ros/ros_clock.hpp"
#include "easy_sm_ros/ros_logger.hpp"
#include "easy_sm_ros/ros_node_interfaces.hpp"
#include "easy_sm_ros/ros_state_base.hpp"
#include "example_interfaces/msg/string.hpp"
#include "rclcpp/create_publisher.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros_test_helpers.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

namespace {

using namespace easy_sm::core;
using namespace easy_sm::ros;
using namespace easy_sm_ros_test;

// 注册全局 ROS 2 测试环境实例
::testing::Environment* const g_ros_env =
    ::testing::AddGlobalTestEnvironment(new RosGlobalEnv());

// 基于 RosStateBase 的测试状态类，进入状态时向指定话题发布字符串并写日志
class TopicPublishTestState : public RosStateBase {
 public:
  // 构造状态并创建 ROS 字符串话题发布器
  TopicPublishTestState(StateId id,
                        RosNodeInterfaces interfaces,
                        const std::string& topic_name)
      : RosStateBase(std::move(id), std::move(interfaces)) {
    pub_ = rclcpp::create_publisher<example_interfaces::msg::String>(
        nodeInterfaces(), topic_name, 10);
  }

  // 进入状态时写日志并发布消息
  void onEnter(StateContext& ctx) override {
    ctx.logger().info("TopicPublishTestState entered: %s%n safe");
    // 待发布的测试字符串消息
    example_interfaces::msg::String msg;
    msg.data = "ros_state_base_ok";
    pub_->publish(msg);
  }

 private:
  // 字符串话题发布器共享指针
  rclcpp::Publisher<example_interfaces::msg::String>::SharedPtr pub_;
};

// 验证 RosNodeInterfaces 兼容 Node 与 LifecycleNode 并拒绝空指针
TEST(RosAdaptersTest, NodeInterfacesFromNodeAndLifecycleNode) {
  // 创建普通 ROS 2 节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("adapters_node"));
  // 提取普通节点九大接口集合
  RosNodeInterfaces node_ifaces(node);
  EXPECT_TRUE(node_ifaces.isValid());
  EXPECT_NE(node_ifaces.get_node_base_interface(), nullptr);
  EXPECT_NE(node_ifaces.get_node_clock_interface(), nullptr);
  EXPECT_NE(node_ifaces.get_node_graph_interface(), nullptr);
  EXPECT_NE(node_ifaces.get_node_logging_interface(), nullptr);
  EXPECT_NE(node_ifaces.get_node_parameters_interface(), nullptr);
  EXPECT_NE(node_ifaces.get_node_services_interface(), nullptr);
  EXPECT_NE(node_ifaces.get_node_timers_interface(), nullptr);
  EXPECT_NE(node_ifaces.get_node_topics_interface(), nullptr);
  EXPECT_NE(node_ifaces.get_node_waitables_interface(), nullptr);

  // 创建 LifecycleNode 生命周期节点实例
  rclcpp_lifecycle::LifecycleNode::SharedPtr lc_node =
      std::make_shared<rclcpp_lifecycle::LifecycleNode>(
          uniqueName("adapters_lc"));
  // 提取生命周期节点九大接口集合
  RosNodeInterfaces lc_ifaces(lc_node);
  EXPECT_TRUE(lc_ifaces.isValid());
  EXPECT_NE(lc_ifaces.node_base, nullptr);
  EXPECT_NE(lc_ifaces.node_waitables, nullptr);

  // 空节点指针应抛出 std::invalid_argument
  rclcpp::Node::SharedPtr null_node;
  // 空生命周期节点指针
  rclcpp_lifecycle::LifecycleNode::SharedPtr null_lc;
  EXPECT_THROW((void)RosNodeInterfaces(null_node), std::invalid_argument);
  EXPECT_THROW((void)RosNodeInterfaces(null_lc), std::invalid_argument);
}

// 验证 RosClock 在默认墙钟模式下保持单调递增
TEST(RosAdaptersTest, RosClockWallTimeMonotonic) {
  // 创建测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("wall_clock_node"));
  // 创建 ROS 时钟适配器
  RosClock clk(node);
  EXPECT_NE(clk.rosClock(), nullptr);

  // 采样起始时间点
  const TimePoint t1 = clk.now();
  std::this_thread::sleep_for(std::chrono::milliseconds(15));
  // 采样结束时间点
  const TimePoint t2 = clk.now();
  EXPECT_GT(t2, t1);
  EXPECT_GE(t2 - t1, std::chrono::milliseconds(10));

  // 空时钟接口指针应抛出 std::invalid_argument
  rclcpp::Clock::SharedPtr null_clk;
  // 空节点时钟接口指针
  rclcpp::node_interfaces::NodeClockInterface::SharedPtr null_iface;
  EXPECT_THROW((void)RosClock(null_clk), std::invalid_argument);
  EXPECT_THROW((void)RosClock(null_iface), std::invalid_argument);
}

// 验证 RosClock 在 use_sim_time=true 下支持 /clock 缺失、推进与倒退跳变防护
TEST(RosAdaptersTest, RosClockSimTimeAbsentAdvancingAndBackwardJump) {
  // 启用仿真时间的节点配置
  rclcpp::NodeOptions opts;
  opts.append_parameter_override("use_sim_time", true);
  // 启用仿真时间的被测节点
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("sim_clock_node"), opts);
  // 独立辅助节点用于发布 /clock 话题
  rclcpp::Node::SharedPtr clock_node =
      std::make_shared<rclcpp::Node>(uniqueName("sim_clock_pub"));
  // /clock 话题发布器
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub =
      clock_node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);

  // 共享 ROS 时钟适配器指针
  std::shared_ptr<RosClock> clk = std::make_shared<RosClock>(node);
  // 尚未发布 /clock 时应返回零时间而不崩溃
  EXPECT_EQ(clk->now().time_since_epoch().count(), 0);

  // 配置 1 秒状态超时用于验证仿真时钟驱动超时
  StateConfig wait_cfg;
  wait_cfg.timeout = std::chrono::seconds(1);
  // 注入 ROS 时钟的状态机配置
  StateMachineOptions sm_opts;
  sm_opts.clock = clk;

  // 状态机构建器实例
  StateMachineBuilder builder(sm_opts);
  builder.addLambdaState("wait", [](LambdaState&) {}, builtin::kRootStateId,
                         wait_cfg)
      .addLambdaState("timed_out", [](LambdaState&) {})
      .setInitialState("wait")
      .onTimeout("wait", "timed_out");

  // 状态机引擎实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);

  // 先发布 100.0s 确保仿真时间有效启动
  ASSERT_TRUE(waitForCondition(
      [&]() { return clk->now() >= TimePoint(std::chrono::seconds(100)); },
      std::chrono::milliseconds(3000),
      [&]() {
        publishSimClock(clock_pub, 100, 0);
        rclcpp::spin_some(node);
      }));
  // 第一基准仿真时间点
  const TimePoint t1 = clk->now();
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 推进至 100.5s：未超过 1s 超时，不应跳转
  ASSERT_TRUE(waitForCondition(
      [&]() {
        return clk->now() >= TimePoint(std::chrono::milliseconds(100500));
      },
      std::chrono::milliseconds(3000),
      [&]() {
        publishSimClock(clock_pub, 100, 500000000u);
        rclcpp::spin_some(node);
      }));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "wait");

  // 回跳 /clock 到 10.0s：高水位单调钳位必须保持不回退且不误触发超时
  for (int i = 0; i < 6; ++i) {
    publishSimClock(clock_pub, 10, 0);
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  // 回跳后采样时间点
  const TimePoint t_back = clk->now();
  EXPECT_GE(t_back, t1);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "wait");
  EXPECT_GE(sm->timeInState(), Duration::zero());

  // 推进至 101.5s（增量 1.5s >= 1.0s 超时阈值）：应正常超时转移
  ASSERT_TRUE(waitForCondition(
      [&]() {
        return clk->now() >= TimePoint(std::chrono::milliseconds(101500));
      },
      std::chrono::milliseconds(3000),
      [&]() {
        publishSimClock(clock_pub, 101, 500000000u);
        rclcpp::spin_some(node);
      }));
  EXPECT_EQ(clk->now() - t1, std::chrono::milliseconds(1500));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "timed_out");
}

// 验证 RosLogger 对格式化特殊字符、空串与超长字符串的安全性
TEST(RosAdaptersTest, RosLoggerFormatStringSafety) {
  // 测试节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("logger_node"));
  // ROS 日志适配器实例
  RosLogger logger(node);
  // 超长日志字符串
  const std::string long_msg(4096, 'A');

  EXPECT_NO_THROW({
    logger.debug("");
    logger.info("%s%n%x%p%d");
    logger.warn("format attack %s%s%n");
    logger.error(long_msg);
  });

  // 空节点日志接口应抛出 std::invalid_argument
  rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr null_logging;
  EXPECT_THROW((void)RosLogger(null_logging), std::invalid_argument);
}

// 验证 RosStateBase 在真实 StateMachine 中构造、校验与发布话题
TEST(RosAdaptersTest, RosStateBaseInsideRunningStateMachine) {
  // 宿主节点实例
  rclcpp::Node::SharedPtr node =
      std::make_shared<rclcpp::Node>(uniqueName("state_base_node"));
  // 唯一测试话题名称
  const std::string topic_name = "/" + uniqueName("sb_topic");
  // 是否收到状态发布消息的原子标志
  std::atomic<bool> received{false};

  // 创建话题订阅者
  rclcpp::Subscription<example_interfaces::msg::String>::SharedPtr sub =
      node->create_subscription<example_interfaces::msg::String>(
          topic_name, 10,
          [&received](const example_interfaces::msg::String::SharedPtr msg) {
            if (msg->data == "ros_state_base_ok") {
              received.store(true);
            }
          });

  // 注入 ROS 时钟与日志器构造状态机
  StateMachineOptions sm_opts;
  sm_opts.clock = std::make_shared<RosClock>(node);
  sm_opts.logger = std::make_shared<RosLogger>(node);

  // 状态机构建器实例
  StateMachineBuilder builder(sm_opts);
  builder
      .addState(std::make_shared<TopicPublishTestState>(
          "pub_state", RosNodeInterfaces(node), topic_name))
      .setInitialState("pub_state");

  // 构建并启动状态机
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_TRUE(waitForCondition(
      [&]() { return received.load(); },
      std::chrono::milliseconds(3000),
      [&]() { rclcpp::spin_some(node); }));

  // 校验无效 RosNodeInterfaces 构造应抛出异常
  RosNodeInterfaces invalid_ifaces;
  EXPECT_THROW((void)RosStateBase("bad", invalid_ifaces),
               std::invalid_argument);
}

}  // 结束匿名命名空间
