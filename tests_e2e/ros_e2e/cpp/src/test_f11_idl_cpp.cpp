#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "easy_sm_msgs/action/execute_task.hpp"
#include "easy_sm_msgs/msg/key_value.hpp"
#include "easy_sm_msgs/msg/state_info.hpp"
#include "easy_sm_msgs/msg/state_machine_status.hpp"
#include "easy_sm_msgs/msg/transition_event.hpp"
#include "easy_sm_msgs/srv/get_status.hpp"
#include "easy_sm_msgs/srv/list_states.hpp"
#include "easy_sm_msgs/srv/post_event.hpp"
#include "easy_sm_msgs/srv/switch_task.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"

namespace {

// 使用 rclcpp CDR 序列化器执行消息往返拷贝的泛型辅助函数
template <
    // 待验证 CDR 序列化往返的 ROS 消息类型
    typename MsgT>
MsgT cdrRoundtrip(const MsgT& input_msg) {
  // CDR 序列化器实例
  rclcpp::Serialization<MsgT> serializer;
  // 序列化字节缓存
  rclcpp::SerializedMessage serialized;
  serializer.serialize_message(&input_msg, &serialized);
  // 反序列化输出消息对象
  MsgT output_msg;
  serializer.deserialize_message(&serialized, &output_msg);
  return output_msg;
}

// 验证 C++17 消费者可正常构造 9 个接口与常量定义（用例 T1-F11-05 C++侧）
TEST(Tier1_F11_CppIdl, T1_F11_05_CppIdlHeadersAndConstants) {
  EXPECT_EQ(easy_sm_msgs::srv::PostEvent::Request::PRIORITY_LOW, 0u);
  EXPECT_EQ(easy_sm_msgs::srv::PostEvent::Request::PRIORITY_NORMAL, 1u);
  EXPECT_EQ(easy_sm_msgs::srv::PostEvent::Request::PRIORITY_HIGH, 2u);
  EXPECT_EQ(easy_sm_msgs::srv::PostEvent::Request::PRIORITY_CRITICAL, 3u);

  EXPECT_EQ(easy_sm_msgs::srv::SwitchTask::Request::PREEMPT_REJECT_IF_BUSY, 0u);
  EXPECT_EQ(easy_sm_msgs::srv::SwitchTask::Request::PREEMPT_GRACEFUL, 1u);
  EXPECT_EQ(easy_sm_msgs::srv::SwitchTask::Request::PREEMPT_FORCE_IMMEDIATE,
            2u);

  // 状态机状态消息实例
  easy_sm_msgs::msg::StateMachineStatus status;
  status.name = "e2e_sm";
  status.running = true;
  status.state.leaf_state = "idle";
  status.state.active_path.push_back("idle");
  status.available_events.push_back("ev.start");
  // 往返反序列化结果
  const easy_sm_msgs::msg::StateMachineStatus decoded = cdrRoundtrip(status);
  EXPECT_EQ(decoded.name, "e2e_sm");
  EXPECT_TRUE(decoded.running);
  EXPECT_EQ(decoded.state.leaf_state, "idle");
}

// 验证越界枚举值在 CDR 传输层可无损往返（用例 T2-F11-01 C++侧）
TEST(Tier2_F11_CppIdl, T2_F11_01_OutOfRangeEnumTransport) {
  // 越界优先级的 PostEvent 请求
  easy_sm_msgs::srv::PostEvent::Request post_req;
  post_req.event_id = "ev.edge";
  post_req.priority = 255u;
  const easy_sm_msgs::srv::PostEvent::Request decoded_post =
      cdrRoundtrip(post_req);
  EXPECT_EQ(decoded_post.priority, 255u);

  // 越界抢占策略的 SwitchTask 请求
  easy_sm_msgs::srv::SwitchTask::Request sw_req;
  sw_req.target_state = "dock";
  sw_req.preempt_policy = 99u;
  const easy_sm_msgs::srv::SwitchTask::Request decoded_sw =
      cdrRoundtrip(sw_req);
  EXPECT_EQ(decoded_sw.preempt_policy, 99u);
}

// 验证默认空构造消息 CDR 往返保持默认值（用例 T2-F11-02 C++侧）
TEST(Tier2_F11_CppIdl, T2_F11_02_DefaultMessagesRoundtrip) {
  // 默认键值消息
  const easy_sm_msgs::msg::KeyValue kv =
      cdrRoundtrip(easy_sm_msgs::msg::KeyValue());
  EXPECT_TRUE(kv.key.empty());
  EXPECT_TRUE(kv.value.empty());
  EXPECT_TRUE(kv.type_hint.empty());

  // 默认状态快照消息
  const easy_sm_msgs::msg::StateInfo st =
      cdrRoundtrip(easy_sm_msgs::msg::StateInfo());
  EXPECT_TRUE(st.leaf_state.empty());
  EXPECT_TRUE(st.active_path.empty());
  EXPECT_DOUBLE_EQ(st.time_in_state_sec, 0.0);
  EXPECT_FALSE(st.is_preempting);

  // 默认转移审计消息
  const easy_sm_msgs::msg::TransitionEvent te =
      cdrRoundtrip(easy_sm_msgs::msg::TransitionEvent());
  EXPECT_FALSE(te.accepted);
  EXPECT_TRUE(te.event_id.empty());
}

// 验证大规模 UTF-8 键值对数组 CDR 无损往返（用例 T2-F11-03 C++侧）
TEST(Tier2_F11_CppIdl, T2_F11_03_LargeUtf8PayloadRoundtrip) {
  // 构造包含 100 条中文 UTF-8 键值对的查询响应
  easy_sm_msgs::srv::GetStatus::Response resp;
  resp.status.name = "巡检状态机";
  resp.status.running = true;
  for (int i = 0; i < 100; ++i) {
    easy_sm_msgs::msg::KeyValue item;
    item.key = "任务键_" + std::to_string(i);
    item.value = "巡检任务_" + std::to_string(i);
    item.type_hint = "string";
    resp.blackboard_summary.push_back(item);
  }
  const easy_sm_msgs::srv::GetStatus::Response decoded = cdrRoundtrip(resp);
  ASSERT_EQ(decoded.blackboard_summary.size(), 100u);
  EXPECT_EQ(decoded.status.name, "巡检状态机");
  EXPECT_EQ(decoded.blackboard_summary[42].value, "巡检任务_42");
}

// 验证边界浮点数在 ExecuteTask 与 StateInfo 中精确传输（用例 T2-F11-04 C++侧）
TEST(Tier2_F11_CppIdl, T2_F11_04_BoundaryFloatValues) {
  // 带负超时值的 ExecuteTask 目标
  easy_sm_msgs::action::ExecuteTask::Goal goal;
  goal.target_state = "charge";
  goal.timeout_sec = -1.0f;
  const easy_sm_msgs::action::ExecuteTask::Goal decoded_goal =
      cdrRoundtrip(goal);
  EXPECT_FLOAT_EQ(decoded_goal.timeout_sec, -1.0f);

  // 带大驻留秒数的 StateInfo
  easy_sm_msgs::msg::StateInfo info;
  info.leaf_state = "idle";
  info.time_in_state_sec = 1e9;
  const easy_sm_msgs::msg::StateInfo decoded_info = cdrRoundtrip(info);
  EXPECT_DOUBLE_EQ(decoded_info.time_in_state_sec, 1e9);
}

}  // 结束匿名命名空间
