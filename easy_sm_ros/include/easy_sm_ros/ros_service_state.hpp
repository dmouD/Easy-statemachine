#pragma once

#include <cstdint>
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
#include "rclcpp/client.hpp"
#include "rclcpp/create_client.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace easy_sm {
namespace ros {

// 异步 ROS 2 Service 状态模板基类，支持非阻塞调用、执行世代隔离与超时挂起请求清理
template <
    // 具体的 ROS 2 Service 消息定义类型
    typename SrvT>
class RosServiceState
    : public RosStateBase,
      public std::enable_shared_from_this<RosServiceState<SrvT>> {
 public:
  // Service 客户端类型别名
  using ServiceClient = rclcpp::Client<SrvT>;

  // Service 请求消息类型别名
  using Request = typename SrvT::Request;

  // Service 响应消息类型别名
  using Response = typename SrvT::Response;

  // Service 共享请求指针类型别名
  using SharedRequest = typename ServiceClient::SharedRequest;

  // Service 共享响应指针类型别名
  using SharedResponse = typename ServiceClient::SharedResponse;

  // Service 共享响应 Future 类型别名
  using SharedFuture = typename ServiceClient::SharedFuture;

  // 基于统一节点接口集合构造异步 Service 状态
  RosServiceState(
      easy_sm::core::StateId id,
      RosNodeInterfaces node_interfaces,
      std::string service_name,
      easy_sm::core::Duration request_timeout = easy_sm::core::Duration::zero(),
      rclcpp::CallbackGroup::SharedPtr callback_group = nullptr)
      : RosStateBase(std::move(id), std::move(node_interfaces)),
        service_name_(std::move(service_name)),
        request_timeout_(request_timeout),
        callback_group_(std::move(callback_group)) {
    if (service_name_.empty()) {
      throw std::invalid_argument("Service name must not be empty");
    }
    client_ = rclcpp::create_client<SrvT>(
        this->nodeInterfaces().node_base,
        this->nodeInterfaces().node_graph,
        this->nodeInterfaces().node_services,
        service_name_,
        rclcpp::ServicesQoS(),
        callback_group_);
  }

  // 基于普通 rclcpp::Node 共享指针构造异步 Service 状态
  RosServiceState(
      easy_sm::core::StateId id,
      const rclcpp::Node::SharedPtr& node,
      std::string service_name,
      easy_sm::core::Duration request_timeout = easy_sm::core::Duration::zero(),
      rclcpp::CallbackGroup::SharedPtr callback_group = nullptr)
      : RosServiceState(std::move(id),
                        RosNodeInterfaces(node),
                        std::move(service_name),
                        request_timeout,
                        std::move(callback_group)) {}

  // 基于生命周期节点 LifecycleNode 共享指针构造异步 Service 状态
  RosServiceState(
      easy_sm::core::StateId id,
      const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
      std::string service_name,
      easy_sm::core::Duration request_timeout = easy_sm::core::Duration::zero(),
      rclcpp::CallbackGroup::SharedPtr callback_group = nullptr)
      : RosServiceState(std::move(id),
                        RosNodeInterfaces(node),
                        std::move(service_name),
                        request_timeout,
                        std::move(callback_group)) {}

  // 默认虚析构函数
  ~RosServiceState() override = default;

  // 获取绑定的 Service 名称
  const std::string& serviceName() const noexcept { return service_name_; }

  // 获取底层 rclcpp::Client 共享指针
  typename ServiceClient::SharedPtr serviceClient() const noexcept {
    return client_;
  }

  // 线程安全查询当前是否存在尚未收到响应的挂起请求
  bool hasPendingRequest() const {
    std::lock_guard<std::mutex> lock(req_mutex_);
    return has_pending_request_ && !request_finished_;
  }

  // 进入状态时非阻塞检查服务端并异步发送请求
  void onEnter(easy_sm::core::StateContext& ctx) override {
    // 记录本次进入对应的执行世代号
    const easy_sm::core::ExecutionEpoch enter_epoch = ctx.epoch();

    // 非阻塞检查服务是否就绪，避免阻塞执行器或状态机调度线程
    if (!client_->service_is_ready()) {
      {
        std::lock_guard<std::mutex> lock(req_mutex_);
        active_epoch_ = enter_epoch;
        has_pending_request_ = false;
        request_finished_ = true;
      }
      onServiceUnavailable(ctx);
      return;
    }

    // 待发送的服务请求共享指针
    SharedRequest req;
    try {
      req = buildRequest(ctx);
    } catch (const std::exception& ex) {
      {
        std::lock_guard<std::mutex> lock(req_mutex_);
        active_epoch_ = enter_epoch;
        has_pending_request_ = false;
        request_finished_ = true;
      }
      ctx.logger().error("RosServiceState[" + id() +
                         "] buildRequest failed: " + ex.what());
      (void)ctx.postEventIfCurrent(
          enter_epoch, easy_sm::core::builtin::kEventStateFailed);
      return;
    } catch (...) {
      {
        std::lock_guard<std::mutex> lock(req_mutex_);
        active_epoch_ = enter_epoch;
        has_pending_request_ = false;
        request_finished_ = true;
      }
      ctx.logger().error("RosServiceState[" + id() +
                         "] buildRequest threw unknown exception");
      (void)ctx.postEventIfCurrent(
          enter_epoch, easy_sm::core::builtin::kEventStateFailed);
      return;
    }

    if (!req) {
      {
        std::lock_guard<std::mutex> lock(req_mutex_);
        active_epoch_ = enter_epoch;
        has_pending_request_ = false;
        request_finished_ = true;
      }
      ctx.logger().error("RosServiceState[" + id() +
                         "] buildRequest returned null request");
      (void)ctx.postEventIfCurrent(
          enter_epoch, easy_sm::core::builtin::kEventStateFailed);
      return;
    }

    // 指向当前状态实例的弱引用
    const std::weak_ptr<RosServiceState<SrvT>> weak_self =
        this->weak_from_this();

    // 将执行上下文拷贝至共享指针以便非 mutable 回调访问并满足 function_traits 约束
    const std::shared_ptr<easy_sm::core::StateContext> ctx_ptr =
        std::make_shared<easy_sm::core::StateContext>(ctx);

    // 在 req_mutex_ 保护下发送请求并记录 request_id，防止回调线程先于赋值到达产生竞态
    try {
      std::lock_guard<std::mutex> lock(req_mutex_);
      active_epoch_ = enter_epoch;
      has_pending_request_ = true;
      request_finished_ = false;

      // 异步发送请求并获取请求序号
      auto sent = client_->async_send_request(
          req,
          [weak_self, ctx_ptr, enter_epoch](SharedFuture future) {
            // 尝试提升弱引用确保状态对象存活
            const std::shared_ptr<RosServiceState<SrvT>> self =
                weak_self.lock();
            if (!self) {
              return;
            }
            {
              std::lock_guard<std::mutex> cb_lock(self->req_mutex_);
              if (enter_epoch != self->active_epoch_ ||
                  self->request_finished_) {
                return;
              }
              self->request_finished_ = true;
              self->has_pending_request_ = false;
            }

            // 接收到的服务响应消息指针
            SharedResponse resp;
            try {
              resp = future.get();
            } catch (const std::exception& ex) {
              ctx_ptr->logger().error("RosServiceState[" + self->id() +
                                      "] future.get failed: " + ex.what());
              (void)ctx_ptr->postEventIfCurrent(
                  enter_epoch, easy_sm::core::builtin::kEventStateFailed);
              return;
            }

            self->onResponse(*ctx_ptr, resp);
          });
      pending_request_id_ = sent.request_id;
    } catch (const std::exception& ex) {
      {
        std::lock_guard<std::mutex> lock(req_mutex_);
        has_pending_request_ = false;
        request_finished_ = true;
      }
      ctx.logger().error("RosServiceState[" + id() +
                         "] async_send_request failed: " + ex.what());
      (void)ctx.postEventIfCurrent(
          enter_epoch, easy_sm::core::builtin::kEventStateFailed);
    }
  }

  // 周期更新时检测请求超时并清理客户端挂起请求队列
  easy_sm::core::UpdateResult onUpdate(easy_sm::core::StateContext& ctx,
                                       easy_sm::core::Duration) override {
    if (request_timeout_ > easy_sm::core::Duration::zero() &&
        ctx.timeInState() >= request_timeout_) {
      // 待移除的超时请求序号
      std::int64_t req_id_to_remove = 0;
      // 标记本次是否命中并处理了超时请求
      bool timed_out = false;
      {
        std::lock_guard<std::mutex> lock(req_mutex_);
        if (has_pending_request_ && !request_finished_) {
          req_id_to_remove = pending_request_id_;
          has_pending_request_ = false;
          request_finished_ = true;
          active_epoch_ = 0;
          timed_out = true;
        }
      }
      if (timed_out) {
        (void)client_->remove_pending_request(req_id_to_remove);
        onTimeout(ctx);
        return easy_sm::core::UpdateResult::Failed;
      }
    }

    std::lock_guard<std::mutex> lock(req_mutex_);
    return request_finished_ ? easy_sm::core::UpdateResult::Idle
                             : easy_sm::core::UpdateResult::Running;
  }

  // 退出状态时使当前世代失效并清理尚未完成的挂起请求，防止客户端内部泄漏
  void onExit(easy_sm::core::StateContext&) override {
    // 待移除的挂起请求序号
    std::int64_t req_id_to_remove = 0;
    // 标记是否需要从客户端挂起表移除请求
    bool should_remove = false;
    {
      std::lock_guard<std::mutex> lock(req_mutex_);
      active_epoch_ = 0;
      should_remove = has_pending_request_ && !request_finished_;
      req_id_to_remove = pending_request_id_;
      has_pending_request_ = false;
      request_finished_ = true;
    }
    if (should_remove) {
      (void)client_->remove_pending_request(req_id_to_remove);
    }
  }

 protected:
  // 由子类构造待发送的 Service 请求消息
  virtual SharedRequest buildRequest(easy_sm::core::StateContext& ctx) = 0;

  // 当服务端在进入状态时未就绪时的回调（默认记录错误并按当前世代投递失败事件）
  virtual void onServiceUnavailable(easy_sm::core::StateContext& ctx) {
    ctx.logger().error("RosServiceState[" + id() + "] service '" +
                       service_name_ + "' is not ready");
    (void)ctx.postEventIfCurrent(
        ctx.epoch(), easy_sm::core::builtin::kEventStateFailed);
  }

  // 收到 Service 响应时的回调（默认在响应有效时投递内置成功事件，否则投递失败事件）
  virtual void onResponse(easy_sm::core::StateContext& ctx,
                          const SharedResponse& response) {
    if (response) {
      (void)ctx.postEventIfCurrent(
          ctx.epoch(), easy_sm::core::builtin::kEventStateSucceeded);
    } else {
      (void)ctx.postEventIfCurrent(
          ctx.epoch(), easy_sm::core::builtin::kEventStateFailed);
    }
  }

  // 当请求超过 request_timeout 仍未收到响应时的回调（默认记录超时警告日志）
  virtual void onTimeout(easy_sm::core::StateContext& ctx) {
    ctx.logger().warn("RosServiceState[" + id() + "] request to '" +
                      service_name_ + "' timed out");
  }

 private:
  // 绑定的 ROS 2 Service 名称
  std::string service_name_;

  // 请求超时时间阈值（零值表示不启用内部请求超时）
  easy_sm::core::Duration request_timeout_{easy_sm::core::Duration::zero()};

  // 可选自定义 Service 客户端回调组指针
  rclcpp::CallbackGroup::SharedPtr callback_group_;

  // 底层 rclcpp::Client 客户端实例指针
  typename ServiceClient::SharedPtr client_;

  // 保护挂起请求状态与世代号的线程安全互斥锁
  mutable std::mutex req_mutex_;

  // 当前活跃执行世代号（0 表示已退出或未发起请求）
  easy_sm::core::ExecutionEpoch active_epoch_{0};

  // 当前挂起请求在客户端中的唯一请求序号
  std::int64_t pending_request_id_{0};

  // 标记是否存在尚未完成的挂起请求
  bool has_pending_request_{false};

  // 标记当前请求是否已终结
  bool request_finished_{true};
};

}  // 结束 ros 命名空间
}  // 结束 easy_sm 命名空间
