#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "easy_sm_ros/ros_node_interfaces.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/callback_group.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace easy_sm {
namespace examples {

// 线程安全且可汇合的本地 Nav2 NavigateToPose 动作服务端桩（用于自检、演示与集成测试）
class Nav2StubServer {
 public:
  // NavigateToPose 动作消息类型别名
  using NavigateToPose = nav2_msgs::action::NavigateToPose;

  // 服务端目标句柄类型别名
  using GoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;

  // 基于普通 rclcpp::Node 共享指针构造 Nav2 桩服务端
  explicit Nav2StubServer(
      const rclcpp::Node::SharedPtr& node,
      const std::string& action_name = "navigate_to_pose",
      rclcpp::CallbackGroup::SharedPtr cb_group = nullptr)
      : Nav2StubServer(easy_sm::ros::RosNodeInterfaces(node),
                       action_name,
                       std::move(cb_group)) {}

  // 基于统一节点接口集合构造 Nav2 桩服务端，默认创建独立 Reentrant 回调组
  explicit Nav2StubServer(
      easy_sm::ros::RosNodeInterfaces node_interfaces,
      const std::string& action_name = "navigate_to_pose",
      rclcpp::CallbackGroup::SharedPtr cb_group = nullptr)
      : cb_group_(std::move(cb_group)) {
    if (!cb_group_) {
      cb_group_ = node_interfaces.node_base->create_callback_group(
          rclcpp::CallbackGroupType::Reentrant);
    }

    server_ = rclcpp_action::create_server<NavigateToPose>(
        node_interfaces.node_base,
        node_interfaces.node_clock,
        node_interfaces.node_logging,
        node_interfaces.node_waitables,
        action_name,
        [this](const rclcpp_action::GoalUUID&,
               std::shared_ptr<const NavigateToPose::Goal> goal) {
          if (!accepting_goals_.load()) {
            return rclcpp_action::GoalResponse::REJECT;
          }
          received_goals.fetch_add(1);
          if (goal) {
            last_goal_x.store(goal->pose.pose.position.x);
            last_goal_y.store(goal->pose.pose.position.y);
          }
          if (reject_next_goal.exchange(false)) {
            rejected_goals.fetch_add(1);
            return rclcpp_action::GoalResponse::REJECT;
          }
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<GoalHandle>) {
          received_cancels.fetch_add(1);
          if (ignore_cancel.load()) {
            return rclcpp_action::CancelResponse::REJECT;
          }
          gate_cv_.notify_all();
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandle> gh) {
          std::lock_guard<std::mutex> lock(workers_mutex_);
          if (!accepting_goals_.load()) {
            orphaned_goals_.push_back(gh);
            return;
          }
          workers_.emplace_back([this, gh]() { executeGoal(gh); });
        },
        rcl_action_server_get_default_options(),
        cb_group_);
  }

  // 禁用拷贝构造函数
  Nav2StubServer(const Nav2StubServer&) = delete;

  // 禁用拷贝赋值运算符
  Nav2StubServer& operator=(const Nav2StubServer&) = delete;

  // 析构函数，自动停止并安全汇合全部动作工作线程后清理滞留句柄
  ~Nav2StubServer() {
    stop();
    // 将停机阶段滞留的句柄移出锁外释放，确保此时服务端指针已彻底销毁
    std::vector<std::shared_ptr<GoalHandle>> to_clear;
    {
      std::lock_guard<std::mutex> lock(workers_mutex_);
      to_clear = std::move(orphaned_goals_);
      orphaned_goals_.clear();
    }
  }

  // 停止桩服务端并按序释放服务端指针、唤醒且汇合所有工作线程（线程安全且幂等）
  void stop() {
    std::lock_guard<std::mutex> stop_lock(stop_mutex_);
    if (stopped_) {
      return;
    }

    // 先禁止继续受理新目标与派生工作线程
    {
      std::lock_guard<std::mutex> lock(workers_mutex_);
      accepting_goals_.store(false);
    }
    stop_requested_.store(true);

    // 严格先于放行工作线程释放服务端指针，防止句柄析构向停机上下文发布结果
    rclcpp_action::Server<NavigateToPose>::SharedPtr server_to_reset;
    server_to_reset.swap(server_);
    server_to_reset.reset();

    // 仅在服务端释放完成后允许工作线程退出并唤醒等待中的线程
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      workers_can_exit_.store(true);
      released_ = true;
    }
    gate_cv_.notify_all();

    // 将线程列表移出锁外逐个 join，避免与工作线程死锁
    std::vector<std::thread> to_join;
    {
      std::lock_guard<std::mutex> lock(workers_mutex_);
      to_join = std::move(workers_);
      workers_.clear();
    }
    for (std::thread& worker : to_join) {
      if (worker.joinable()) {
        worker.join();
      }
    }
    stopped_ = true;
  }

  // 手动放行处于 hold_until_released 模式的目标执行线程
  void release() {
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      released_ = true;
    }
    gate_cv_.notify_all();
  }

  // 复位手动放行门控标志以便后续测试复用
  void resetReleaseGate() {
    std::lock_guard<std::mutex> lock(gate_mutex_);
    released_ = false;
  }

  // 获取服务端使用的回调组指针
  rclcpp::CallbackGroup::SharedPtr callbackGroup() const noexcept {
    return cb_group_;
  }

  // 每步反馈之间的执行延迟毫秒数
  std::atomic<int> step_delay_ms{30};

  // 模拟导航到达目标所需的总反馈步数
  std::atomic<int> total_steps{4};

  // 是否在下次执行中主动中止目标（单次触发后自动复位）
  std::atomic<bool> abort_next_goal{false};

  // 是否在下次受理阶段拒绝目标（单次触发后自动复位）
  std::atomic<bool> reject_next_goal{false};

  // 是否拒绝客户端发来的取消请求
  std::atomic<bool> ignore_cancel{false};

  // 是否在收到取消请求后延迟返回成功（用于验证执行世代隔离）
  std::atomic<bool> delayed_succeed_after_cancel{false};

  // 是否阻塞等待 release() 放行后再完成目标
  std::atomic<bool> hold_until_released{false};

  // 已收到的目标总数计数器
  std::atomic<int> received_goals{0};

  // 已收到的取消请求总数计数器
  std::atomic<int> received_cancels{0};

  // 已成功完成的目标总数计数器
  std::atomic<int> succeeded_goals{0};

  // 已成功取消的目标总数计数器
  std::atomic<int> canceled_goals{0};

  // 已主动中止的目标总数计数器
  std::atomic<int> aborted_goals{0};

  // 已在受理阶段拒绝的目标总数计数器
  std::atomic<int> rejected_goals{0};

  // 最近一次收到目标点的 X 坐标
  std::atomic<double> last_goal_x{0.0};

  // 最近一次收到目标点的 Y 坐标
  std::atomic<double> last_goal_y{0.0};

 private:
  // 检查是否需要安全退出工作线程（停机或上下文关闭时等待服务端指针释放完成）
  bool shouldStopSafely() {
    if (workers_can_exit_.load()) {
      return true;
    }
    if (stop_requested_.load() || !rclcpp::ok()) {
      std::unique_lock<std::mutex> lock(gate_mutex_);
      gate_cv_.wait(lock, [this]() { return workers_can_exit_.load(); });
      return true;
    }
    return false;
  }

  // 在工作线程中执行单个 NavigateToPose 目标的反馈、取消、中止或成功流程
  void executeGoal(const std::shared_ptr<GoalHandle>& gh) {
    try {
      // 待填充并发布的导航反馈消息
      auto feedback = std::make_shared<NavigateToPose::Feedback>();
      // 待填充并提交的导航结果消息
      auto result = std::make_shared<NavigateToPose::Result>();
      result->error_code = NavigateToPose::Result::NONE;
      result->error_msg = "";

      // 处于门控阻塞模式时等待外部放行、取消或停止信号
      if (hold_until_released.load()) {
        {
          std::unique_lock<std::mutex> lock(gate_mutex_);
          gate_cv_.wait(lock, [this, &gh]() {
            return released_ || workers_can_exit_.load() ||
                   (!ignore_cancel.load() && gh->is_canceling()) ||
                   !rclcpp::ok();
          });
        }
        if (shouldStopSafely()) {
          return;
        }
        if (!ignore_cancel.load() && gh->is_canceling()) {
          if (delayed_succeed_after_cancel.load()) {
            // 等待一小段时间后仍发送延迟成功结果以测试过期回调隔离
            const int delay_ms = std::max(1, step_delay_ms.load());
            {
              std::unique_lock<std::mutex> lock(gate_mutex_);
              gate_cv_.wait_for(
                  lock, std::chrono::milliseconds(delay_ms), [this]() {
                    return workers_can_exit_.load() || !rclcpp::ok();
                  });
            }
            if (shouldStopSafely()) {
              return;
            }
            gh->succeed(result);
            succeeded_goals.fetch_add(1);
            return;
          }
          result->error_msg = "goal canceled";
          gh->canceled(result);
          canceled_goals.fetch_add(1);
          return;
        }
        if (abort_next_goal.exchange(false)) {
          result->error_code = 1;
          result->error_msg = "navigation aborted";
          gh->abort(result);
          aborted_goals.fetch_add(1);
          return;
        }
        feedback->current_pose.header.frame_id = "map";
        feedback->current_pose.pose = gh->get_goal()->pose.pose;
        feedback->distance_remaining = 0.5f;
        gh->publish_feedback(feedback);
        gh->succeed(result);
        succeeded_goals.fetch_add(1);
        return;
      }

      // 短暂等待，确保同进程 Action 反馈通道已完成图匹配
      {
        std::unique_lock<std::mutex> lock(gate_mutex_);
        gate_cv_.wait_for(
            lock, std::chrono::milliseconds(20), [this, &gh]() {
              return workers_can_exit_.load() ||
                     (!ignore_cancel.load() && gh->is_canceling()) ||
                     !rclcpp::ok();
            });
      }

      // 本次目标需要发布的反馈总步数
      const int steps = std::max(1, total_steps.load());
      // 每步反馈之间的间隔毫秒数
      const int delay_ms = std::max(1, step_delay_ms.load());

      for (int step = 0; step < steps; ++step) {
        if (shouldStopSafely()) {
          return;
        }
        if (!ignore_cancel.load() && gh->is_canceling()) {
          if (delayed_succeed_after_cancel.load()) {
            {
              std::unique_lock<std::mutex> lock(gate_mutex_);
              gate_cv_.wait_for(
                  lock, std::chrono::milliseconds(delay_ms), [this]() {
                    return workers_can_exit_.load() || !rclcpp::ok();
                  });
            }
            if (shouldStopSafely()) {
              return;
            }
            gh->succeed(result);
            succeeded_goals.fetch_add(1);
            return;
          }
          result->error_msg = "goal canceled";
          gh->canceled(result);
          canceled_goals.fetch_add(1);
          return;
        }
        if (abort_next_goal.exchange(false)) {
          result->error_code = 1;
          result->error_msg = "navigation aborted";
          gh->abort(result);
          aborted_goals.fetch_add(1);
          return;
        }

        feedback->current_pose.header.frame_id = "map";
        feedback->current_pose.pose = gh->get_goal()->pose.pose;
        feedback->distance_remaining =
            static_cast<float>(steps - step) * 0.5f;
        feedback->number_of_recoveries = 0;
        feedback->navigation_time.sec = 0;
        feedback->navigation_time.nanosec =
            static_cast<std::uint32_t>((step + 1) * delay_ms) * 1000000U;
        gh->publish_feedback(feedback);

        {
          std::unique_lock<std::mutex> lock(gate_mutex_);
          gate_cv_.wait_for(
              lock, std::chrono::milliseconds(delay_ms), [this, &gh]() {
                return workers_can_exit_.load() ||
                       (!ignore_cancel.load() && gh->is_canceling()) ||
                       !rclcpp::ok();
              });
        }
      }

      if (shouldStopSafely()) {
        return;
      }
      if (!ignore_cancel.load() && gh->is_canceling()) {
        if (delayed_succeed_after_cancel.load()) {
          gh->succeed(result);
          succeeded_goals.fetch_add(1);
          return;
        }
        result->error_msg = "goal canceled";
        gh->canceled(result);
        canceled_goals.fetch_add(1);
        return;
      }
      if (abort_next_goal.exchange(false)) {
        result->error_code = 1;
        result->error_msg = "navigation aborted";
        gh->abort(result);
        aborted_goals.fetch_add(1);
        return;
      }

      gh->succeed(result);
      succeeded_goals.fetch_add(1);
    } catch (const std::exception&) {
      // 节点停机或外部关闭上下文期间等待服务端释放后再退出，防止句柄析构发布结果
      (void)shouldStopSafely();
    } catch (...) {
      // 捕获未知异常并等待服务端释放完成后再安全退出工作线程
      (void)shouldStopSafely();
    }
  }

  // 动作服务端专用可重入回调组指针
  rclcpp::CallbackGroup::SharedPtr cb_group_;

  // 底层 ROS 2 NavigateToPose 动作服务端指针
  rclcpp_action::Server<NavigateToPose>::SharedPtr server_;

  // 串行化停止流程并保证 stop() 幂等完成的互斥锁
  std::mutex stop_mutex_;

  // 标记桩服务端是否已完成停止与全部线程汇合
  bool stopped_{false};

  // 保护工作线程列表与滞留句柄列表的互斥锁
  std::mutex workers_mutex_;

  // 活跃且可汇合的工作线程容器
  std::vector<std::thread> workers_;

  // 暂存停机阶段受理但未派生线程的目标句柄，延后至析构时清理
  std::vector<std::shared_ptr<GoalHandle>> orphaned_goals_;

  // 保护条件变量等待与门控标志的互斥锁
  std::mutex gate_mutex_;

  // 用于快速唤醒取消或停止流程的条件变量
  std::condition_variable gate_cv_;

  // 手动放行门控标志位
  bool released_{false};

  // 标记是否仍允许受理并派生新目标工作线程
  std::atomic<bool> accepting_goals_{true};

  // 桩服务端停止请求标志位
  std::atomic<bool> stop_requested_{false};

  // 标记服务端指针已释放且工作线程可安全退出
  std::atomic<bool> workers_can_exit_{false};
};

}  // 结束 examples 命名空间
}  // 结束 easy_sm 命名空间
