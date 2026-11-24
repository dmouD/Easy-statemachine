#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "example_interfaces/action/fibonacci.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace easy_sm_ros_e2e {

// 本地可控 Fibonacci 动作服务端桩类
class StubFibonacciServer {
 public:
  // 目标句柄简写类型
  using GoalHandle =
      rclcpp_action::ServerGoalHandle<example_interfaces::action::Fibonacci>;

  // 构造并注册本地 Fibonacci 动作服务端
  StubFibonacciServer(const rclcpp::Node::SharedPtr& node,
                      const std::string& action_name) {
    server_ = rclcpp_action::create_server<
        example_interfaces::action::Fibonacci>(
        node, action_name,
        [this](const rclcpp_action::GoalUUID&,
               std::shared_ptr<
                   const example_interfaces::action::Fibonacci::Goal>) {
          received_goals.fetch_add(1);
          return reject_goals.load()
                     ? rclcpp_action::GoalResponse::REJECT
                     : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<GoalHandle>) {
          received_cancels.fetch_add(1);
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandle> goal_handle) {
          std::thread([this, goal_handle]() { execute(goal_handle); }).detach();
        });
  }

  // 是否直接拒绝新目标标志
  std::atomic<bool> reject_goals{false};

  // 是否以 ABORTED 结束目标标志
  std::atomic<bool> abort_goals{false};

  // 取消后延迟回传结果时长（毫秒）
  std::atomic<int> delay_ms{20};

  // 累计接收到的目标数
  std::atomic<int> received_goals{0};

  // 累计接收到的取消请求数
  std::atomic<int> received_cancels{0};

 private:
  // 在工作线程中执行反馈发送与结果回传
  void execute(const std::shared_ptr<GoalHandle> goal_handle) {
    // 短暂等待确保同一进程内客户端完成目标受理与反馈话题匹配
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    // 反馈消息对象
    std::shared_ptr<example_interfaces::action::Fibonacci::Feedback> fb =
        std::make_shared<example_interfaces::action::Fibonacci::Feedback>();
    fb->sequence = {0, 1};
    for (int step = 0; step < 3; ++step) {
      if (goal_handle->is_canceling()) {
        std::shared_ptr<example_interfaces::action::Fibonacci::Result> res =
            std::make_shared<example_interfaces::action::Fibonacci::Result>();
        res->sequence = fb->sequence;
        goal_handle->canceled(res);
        return;
      }
      fb->sequence.push_back(step + 1);
      goal_handle->publish_feedback(fb);
      std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms.load()));
    }
    if (goal_handle->is_canceling()) {
      std::shared_ptr<example_interfaces::action::Fibonacci::Result> res =
          std::make_shared<example_interfaces::action::Fibonacci::Result>();
      res->sequence = fb->sequence;
      goal_handle->canceled(res);
      return;
    }
    std::shared_ptr<example_interfaces::action::Fibonacci::Result> res =
        std::make_shared<example_interfaces::action::Fibonacci::Result>();
    res->sequence = fb->sequence;
    if (abort_goals.load()) {
      goal_handle->abort(res);
    } else {
      goal_handle->succeed(res);
    }
  }

  // 动作服务端共享指针
  rclcpp_action::Server<example_interfaces::action::Fibonacci>::SharedPtr
      server_;
};

// 本地可控 Nav2 NavigateToPose 动作服务端桩类
class StubNavigateToPoseServer {
 public:
  // 目标句柄简写类型
  using GoalHandle =
      rclcpp_action::ServerGoalHandle<nav2_msgs::action::NavigateToPose>;

  // 构造并注册本地 NavigateToPose 动作服务端
  StubNavigateToPoseServer(const rclcpp::Node::SharedPtr& node,
                           const std::string& action_name) {
    server_ = rclcpp_action::create_server<nav2_msgs::action::NavigateToPose>(
        node, action_name,
        [this](const rclcpp_action::GoalUUID&,
               std::shared_ptr<
                   const nav2_msgs::action::NavigateToPose::Goal>) {
          received_goals.fetch_add(1);
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<GoalHandle>) {
          received_cancels.fetch_add(1);
          return ignore_cancel.load()
                     ? rclcpp_action::CancelResponse::REJECT
                     : rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandle> goal_handle) {
          std::thread([this, goal_handle]() { execute(goal_handle); }).detach();
        });
  }

  // 是否拒绝取消请求标志
  std::atomic<bool> ignore_cancel{false};

  // 取消后是否仍延迟回传 SUCCEEDED 用于验证 epoch 隔离
  std::atomic<bool> delayed_succeed_after_cancel{false};

  // 执行阶段总等待时长（毫秒）
  std::atomic<int> exec_delay_ms{150};

  // 累计接收到的导航目标数
  std::atomic<int> received_goals{0};

  // 累计接收到的取消请求数
  std::atomic<int> received_cancels{0};

 private:
  // 在工作线程中执行导航反馈与结果发送
  void execute(const std::shared_ptr<GoalHandle> goal_handle) {
    // 导航反馈消息对象
    std::shared_ptr<nav2_msgs::action::NavigateToPose::Feedback> fb =
        std::make_shared<nav2_msgs::action::NavigateToPose::Feedback>();
    fb->distance_remaining = 2.0f;
    goal_handle->publish_feedback(fb);
    std::this_thread::sleep_for(
        std::chrono::milliseconds(exec_delay_ms.load()));
    // 导航结果消息对象
    std::shared_ptr<nav2_msgs::action::NavigateToPose::Result> res =
        std::make_shared<nav2_msgs::action::NavigateToPose::Result>();
    if (goal_handle->is_canceling() && !delayed_succeed_after_cancel.load()) {
      goal_handle->canceled(res);
      return;
    }
    if (delayed_succeed_after_cancel.load()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(300));
    }
    goal_handle->succeed(res);
  }

  // Nav2 动作服务端共享指针
  rclcpp_action::Server<nav2_msgs::action::NavigateToPose>::SharedPtr server_;
};

// 本地可控 SetBool 服务服务端桩类
class StubSetBoolServer {
 public:
  // 构造并注册本地 SetBool 服务端
  StubSetBoolServer(const rclcpp::Node::SharedPtr& node,
                    const std::string& service_name) {
    srv_ = node->create_service<std_srvs::srv::SetBool>(
        service_name,
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
               std::shared_ptr<std_srvs::srv::SetBool::Response> resp) {
          request_count.fetch_add(1);
          const int delay = response_delay_ms.load();
          if (delay > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(delay));
          }
          resp->success = req->data;
          resp->message = req->data ? "ok" : "rejected";
        });
  }

  // 响应前附加延迟时长（毫秒）
  std::atomic<int> response_delay_ms{0};

  // 累计接收到的服务请求数
  std::atomic<int> request_count{0};

 private:
  // ROS 2 服务对象共享指针
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_;
};

// 本地模拟 /clock 发布助手函数
inline void publishSimClock(
    const rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr& pub,
    int32_t sec,
    uint32_t nanosec = 0) {
  // 构造时钟消息并发布
  rosgraph_msgs::msg::Clock msg;
  msg.clock.sec = sec;
  msg.clock.nanosec = nanosec;
  pub->publish(msg);
}

}  // 结束 easy_sm_ros_e2e 命名空间
