#pragma once

#include <exception>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

#include "easy_sm/core/types.hpp"
#include "easy_sm_ros/ros_node_interfaces.hpp"
#include "easy_sm_ros/ros_state_base.hpp"
#include "rclcpp/callback_group.hpp"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace easy_sm {
namespace ros {

// 异步 ROS 2 Action 状态模板基类，支持执行世代隔离与两阶段协作式抢占取消
template <
    // 具体的 ROS 2 Action 消息定义类型
    typename ActionT>
class RosActionState
    : public RosStateBase,
      public std::enable_shared_from_this<RosActionState<ActionT>> {
 public:
  // Action 客户端类型别名
  using ActionClient = rclcpp_action::Client<ActionT>;

  // Action 目标请求类型别名
  using Goal = typename ActionT::Goal;

  // Action 反馈消息类型别名
  using Feedback = typename ActionT::Feedback;

  // Action 客户端目标句柄类型别名
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;

  // Action 执行包装结果类型别名
  using WrappedResult = typename GoalHandle::WrappedResult;

  // Action 取消服务响应类型别名
  using CancelResponse = typename ActionClient::CancelResponse;

  // 基于统一节点接口集合构造异步 Action 状态
  RosActionState(easy_sm::core::StateId id,
                 RosNodeInterfaces node_interfaces,
                 std::string action_name,
                 rclcpp::CallbackGroup::SharedPtr callback_group = nullptr)
      : RosStateBase(std::move(id), std::move(node_interfaces)),
        action_name_(std::move(action_name)),
        callback_group_(std::move(callback_group)) {
    if (action_name_.empty()) {
      throw std::invalid_argument("Action name must not be empty");
    }
    client_ = rclcpp_action::create_client<ActionT>(
        this->nodeInterfaces().node_base,
        this->nodeInterfaces().node_graph,
        this->nodeInterfaces().node_logging,
        this->nodeInterfaces().node_waitables,
        action_name_,
        callback_group_);
  }

  // 基于普通 rclcpp::Node 共享指针构造异步 Action 状态
  RosActionState(easy_sm::core::StateId id,
                 const rclcpp::Node::SharedPtr& node,
                 std::string action_name,
                 rclcpp::CallbackGroup::SharedPtr callback_group = nullptr)
      : RosActionState(std::move(id),
                       RosNodeInterfaces(node),
                       std::move(action_name),
                       std::move(callback_group)) {}

  // 基于生命周期节点 LifecycleNode 共享指针构造异步 Action 状态
  RosActionState(easy_sm::core::StateId id,
                 const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
                 std::string action_name,
                 rclcpp::CallbackGroup::SharedPtr callback_group = nullptr)
      : RosActionState(std::move(id),
                       RosNodeInterfaces(node),
                       std::move(action_name),
                       std::move(callback_group)) {}

  // 默认虚析构函数
  ~RosActionState() override = default;

  // 获取绑定的 Action 名称
  const std::string& actionName() const noexcept { return action_name_; }

  // 获取底层 rclcpp_action 客户端共享指针
  typename ActionClient::SharedPtr actionClient() const noexcept {
    return client_;
  }

  // 线程安全查询当前是否存在尚未终结的活跃目标
  bool hasActiveGoal() const {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    return active_goal_handle_ != nullptr && !goal_finished_;
  }

  // 进入状态时非阻塞检查服务端并异步发送 Action 目标
  void onEnter(easy_sm::core::StateContext& ctx) override {
    // 记录本次进入对应的执行世代号，供所有异步回调比对
    const easy_sm::core::ExecutionEpoch enter_epoch = ctx.epoch();
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      active_epoch_ = enter_epoch;
      goal_finished_ = false;
      goal_rejected_ = false;
      cancel_sent_ = false;
      cancel_rejected_ = false;
      cancel_requested_before_accept_ = false;
      active_goal_handle_.reset();
    }

    // 指向当前状态实例的弱引用，防止异步回调延后执行时悬垂
    const std::weak_ptr<RosActionState<ActionT>> weak_self =
        this->weak_from_this();

    // 注册取消令牌监听，支持任意线程紧急抢占触发动作取消
    ctx.cancelToken().onCancel([weak_self, enter_epoch]() {
      // 尝试提升弱引用确保状态对象仍存活
      const std::shared_ptr<RosActionState<ActionT>> self = weak_self.lock();
      if (!self) {
        return;
      }
      // 暂存待取消的目标句柄副本
      typename GoalHandle::SharedPtr gh_to_cancel;
      // 标记是否应立即发送取消请求
      bool send_cancel = false;
      {
        std::lock_guard<std::mutex> lock(self->goal_mutex_);
        if (enter_epoch != self->active_epoch_ || self->goal_finished_) {
          return;
        }
        self->cancel_requested_before_accept_ = true;
        if (self->active_goal_handle_ != nullptr && !self->cancel_sent_) {
          gh_to_cancel = self->active_goal_handle_;
          self->cancel_sent_ = true;
          send_cancel = true;
        }
      }
      if (send_cancel && gh_to_cancel != nullptr) {
        self->safeAsyncCancel(gh_to_cancel, enter_epoch);
      }
    });

    // 非阻塞检查动作服务端是否就绪，避免阻塞执行器或状态机调度线程
    if (!client_->action_server_is_ready()) {
      {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        if (active_epoch_ == enter_epoch) {
          goal_finished_ = true;
        }
      }
      onServerUnavailable(ctx);
      return;
    }

    // 待发送的目标消息对象
    Goal goal;
    try {
      goal = buildGoal(ctx);
    } catch (const std::exception& ex) {
      {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        if (active_epoch_ == enter_epoch) {
          goal_finished_ = true;
        }
      }
      ctx.logger().error("RosActionState[" + id() + "] buildGoal failed: " +
                         ex.what());
      (void)ctx.postEventIfCurrent(
          enter_epoch, easy_sm::core::builtin::kEventStateFailed);
      return;
    } catch (...) {
      {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        if (active_epoch_ == enter_epoch) {
          goal_finished_ = true;
        }
      }
      ctx.logger().error("RosActionState[" + id() +
                         "] buildGoal threw unknown exception");
      (void)ctx.postEventIfCurrent(
          enter_epoch, easy_sm::core::builtin::kEventStateFailed);
      return;
    }

    // 构造异步发送目标选项并绑定带世代校验的三段回调
    typename ActionClient::SendGoalOptions send_options;

    send_options.goal_response_callback =
        [weak_self, ctx, enter_epoch](
            typename GoalHandle::SharedPtr gh) mutable {
          // 尝试提升弱引用确保状态对象存活
          const std::shared_ptr<RosActionState<ActionT>> self =
              weak_self.lock();
          if (!self) {
            return;
          }

          // 标记当前世代是否已过期或已提前退出
          bool stale_or_finished = false;
          // 标记是否因抢占先于受理到达而需立即补发取消
          bool should_cancel_now = false;
          {
            std::lock_guard<std::mutex> lock(self->goal_mutex_);
            if (enter_epoch != self->active_epoch_ || self->goal_finished_) {
              stale_or_finished = true;
            } else if (!gh) {
              self->goal_rejected_ = true;
              self->goal_finished_ = true;
            } else {
              self->active_goal_handle_ = gh;
              if (self->cancel_requested_before_accept_ &&
                  !self->cancel_sent_) {
                self->cancel_sent_ = true;
                should_cancel_now = true;
              }
            }
          }

          if (stale_or_finished) {
            if (gh != nullptr) {
              self->safeAsyncCancel(gh, 0);
              self->client_->stop_callbacks(gh);
            }
            return;
          }
          if (!gh) {
            self->onGoalRejected(ctx);
            return;
          }
          if (should_cancel_now) {
            self->safeAsyncCancel(gh, enter_epoch);
          }
        };

    send_options.feedback_callback =
        [weak_self, ctx, enter_epoch](
            typename GoalHandle::SharedPtr,
            const std::shared_ptr<const Feedback> feedback) mutable {
          // 尝试提升弱引用确保状态对象存活
          const std::shared_ptr<RosActionState<ActionT>> self =
              weak_self.lock();
          if (!self || !feedback) {
            return;
          }
          {
            std::lock_guard<std::mutex> lock(self->goal_mutex_);
            if (enter_epoch != self->active_epoch_ || self->goal_finished_) {
              return;
            }
          }
          self->onFeedback(ctx, feedback);
        };

    send_options.result_callback =
        [weak_self, ctx, enter_epoch](const WrappedResult& result) mutable {
          // 尝试提升弱引用确保状态对象存活
          const std::shared_ptr<RosActionState<ActionT>> self =
              weak_self.lock();
          if (!self) {
            return;
          }
          {
            std::lock_guard<std::mutex> lock(self->goal_mutex_);
            if (enter_epoch != self->active_epoch_ || self->goal_finished_) {
              return;
            }
            self->goal_finished_ = true;
            self->active_goal_handle_.reset();
          }
          self->onResult(ctx, result);
        };

    try {
      (void)client_->async_send_goal(goal, send_options);
    } catch (const std::exception& ex) {
      {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        if (active_epoch_ == enter_epoch) {
          goal_finished_ = true;
        }
      }
      ctx.logger().error("RosActionState[" + id() +
                         "] async_send_goal failed: " + ex.what());
      (void)ctx.postEventIfCurrent(
          enter_epoch, easy_sm::core::builtin::kEventStateFailed);
    }
  }

  // 收到协作式抢占请求时异步取消活跃目标并决定立即或异步退出
  easy_sm::core::PreemptAck onPreemptRequested(
      easy_sm::core::StateContext& ctx, const std::string&) override {
    // 需要发送取消请求的目标句柄副本
    typename GoalHandle::SharedPtr gh_to_cancel;
    // 是否需要立即发送取消请求
    bool send_now = false;
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      if (goal_finished_) {
        return easy_sm::core::PreemptAck::Immediate;
      }
      cancel_requested_before_accept_ = true;
      gh_to_cancel = active_goal_handle_;
      if (gh_to_cancel != nullptr && !cancel_sent_) {
        cancel_sent_ = true;
        send_now = true;
      }
    }
    if (send_now && gh_to_cancel != nullptr) {
      safeAsyncCancel(gh_to_cancel, ctx.epoch());
    }
    return easy_sm::core::PreemptAck::AsyncCleanup;
  }

  // 异步抢占清理阶段检查 Action 取消与终结状态
  easy_sm::core::PreemptCleanupStatus onPreemptUpdate(
      easy_sm::core::StateContext&, easy_sm::core::Duration) override {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    if (goal_finished_ || goal_rejected_) {
      return easy_sm::core::PreemptCleanupStatus::CleanedUp;
    }
    if (cancel_rejected_) {
      return easy_sm::core::PreemptCleanupStatus::Failed;
    }
    return easy_sm::core::PreemptCleanupStatus::InProgress;
  }

  // 退出状态时使当前世代失效并先取消未终结目标再停止回调以防句柄泄漏
  void onExit(easy_sm::core::StateContext&) override {
    // 退出时仍持有的目标句柄副本
    typename GoalHandle::SharedPtr gh_to_cleanup;
    // 是否需要兜底发送取消请求
    bool need_cancel = false;
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      active_epoch_ = 0;
      gh_to_cleanup = active_goal_handle_;
      need_cancel =
          (gh_to_cleanup != nullptr && !goal_finished_ && !cancel_sent_);
      if (need_cancel) {
        cancel_sent_ = true;
      }
      goal_finished_ = true;
      active_goal_handle_.reset();
    }

    if (need_cancel && gh_to_cleanup != nullptr) {
      safeAsyncCancel(gh_to_cleanup, 0);
    }
    if (gh_to_cleanup != nullptr) {
      client_->stop_callbacks(gh_to_cleanup);
    }
  }

 protected:
  // 由子类构造待发送的 Action 目标请求
  virtual Goal buildGoal(easy_sm::core::StateContext& ctx) = 0;

  // 当服务端在进入状态时未就绪时的回调（默认记录错误并按当前世代投递失败事件）
  virtual void onServerUnavailable(easy_sm::core::StateContext& ctx) {
    ctx.logger().error("RosActionState[" + id() + "] action server '" +
                       action_name_ + "' is not ready");
    (void)ctx.postEventIfCurrent(
        ctx.epoch(), easy_sm::core::builtin::kEventStateFailed);
  }

  // 当发送的目标被服务端拒绝时的回调（默认记录错误并按当前世代投递失败事件）
  virtual void onGoalRejected(easy_sm::core::StateContext& ctx) {
    ctx.logger().error("RosActionState[" + id() + "] goal rejected by '" +
                       action_name_ + "'");
    (void)ctx.postEventIfCurrent(
        ctx.epoch(), easy_sm::core::builtin::kEventStateFailed);
  }

  // 收到 Action 反馈消息时的可选回调（仅在当前世代活跃时触发）
  virtual void onFeedback(easy_sm::core::StateContext& ctx,
                          const std::shared_ptr<const Feedback>& feedback) {
    (void)ctx;
    (void)feedback;
  }

  // 收到 Action 最终结果时的回调（默认按结果码投递成功或失败事件）
  virtual void onResult(easy_sm::core::StateContext& ctx,
                        const WrappedResult& result) {
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
      (void)ctx.postEventIfCurrent(
          ctx.epoch(), easy_sm::core::builtin::kEventStateSucceeded);
    } else {
      (void)ctx.postEventIfCurrent(
          ctx.epoch(), easy_sm::core::builtin::kEventStateFailed);
    }
  }

 private:
  // 异常安全地异步发送目标取消请求，内部捕获未知句柄与底层 RCL 异常
  void safeAsyncCancel(const typename GoalHandle::SharedPtr& goal_handle,
                       easy_sm::core::ExecutionEpoch expected_epoch) {
    if (!goal_handle || !client_) {
      return;
    }
    // 指向当前状态实例的弱引用
    const std::weak_ptr<RosActionState<ActionT>> weak_self =
        this->weak_from_this();
    try {
      (void)client_->async_cancel_goal(
          goal_handle,
          [weak_self,
           expected_epoch](typename CancelResponse::SharedPtr response) {
            if (!response || expected_epoch == 0) {
              return;
            }
            // 尝试提升弱引用更新取消拒绝标记
            const std::shared_ptr<RosActionState<ActionT>> self =
                weak_self.lock();
            if (!self) {
              return;
            }
            std::lock_guard<std::mutex> lock(self->goal_mutex_);
            if (expected_epoch == self->active_epoch_ &&
                response->return_code == CancelResponse::ERROR_REJECTED) {
              self->cancel_rejected_ = true;
            }
          });
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError&) {
      // 目标已终结或句柄已由 client 内部移除，安全忽略
    } catch (const rclcpp::exceptions::RCLError&) {
      // 节点关闭或底层 RCL 句柄失效时安全忽略
    }
  }

  // 绑定的 ROS 2 Action 名称
  std::string action_name_;

  // 可选自定义 Action 客户端回调组指针
  rclcpp::CallbackGroup::SharedPtr callback_group_;

  // 底层 rclcpp_action 客户端实例指针
  typename ActionClient::SharedPtr client_;

  // 保护目标句柄与异步抢占状态的线程安全互斥锁
  mutable std::mutex goal_mutex_;

  // 当前活跃执行世代号（0 表示未在执行或已退出）
  easy_sm::core::ExecutionEpoch active_epoch_{0};

  // 当前已受理且尚未终结的目标句柄指针
  typename GoalHandle::SharedPtr active_goal_handle_;

  // 标记当前目标是否已进入终结态
  bool goal_finished_{true};

  // 标记当前目标是否被服务端拒绝
  bool goal_rejected_{false};

  // 标记是否已经下发过取消请求
  bool cancel_sent_{false};

  // 标记服务端是否明确拒绝取消请求
  bool cancel_rejected_{false};

  // 标记在目标响应受理前是否已收到取消或抢占请求
  bool cancel_requested_before_accept_{false};
};

}  // 结束 ros 命名空间
}  // 结束 easy_sm 命名空间
