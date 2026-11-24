#pragma once

#include <string>
#include <utility>

#include "easy_sm/core/event.hpp"
#include "easy_sm/core/state_context.hpp"
#include "easy_sm/core/transition.hpp"
#include "easy_sm/core/types.hpp"

namespace easy_sm {
namespace core {

// 状态转移审计记录结构体，供观测钩子记录每次转移或拒绝详情
struct TransitionRecord {
  // 转移前所处的叶子状态标识
  StateId from_leaf;

  // 转移后目标叶子状态标识
  StateId to_leaf;

  // 触发本次转移的事件标识
  EventId event_id;

  // 转移或拒绝原因说明
  std::string reason;

  // 转移记录产生的时间戳
  TimePoint timestamp{};

  // 本次转移是否被接受执行
  bool accepted{true};

  // 默认构造函数
  TransitionRecord() = default;

  // 参数化构造函数，兼容 C++14 花括号初始化
  TransitionRecord(StateId from_state,
                   StateId to_state,
                   EventId ev_id,
                   std::string detail_reason = "",  // 转移或拒绝详细说明
                   TimePoint ts = TimePoint(),  // 记录生成时间戳
                   bool is_accepted = true)  // 转移是否被接受执行
      : from_leaf(std::move(from_state)),
        to_leaf(std::move(to_state)),
        event_id(std::move(ev_id)),
        reason(std::move(detail_reason)),
        timestamp(ts),
        accepted(is_accepted) {}
};

// 只读状态机观测钩子接口（用于 ROS 话题发布、审计记录与性能埋点）
class IStateMachineObserver {
 public:
  // 虚析构函数
  virtual ~IStateMachineObserver() = default;

  // 状态进入通知回调
  virtual void onStateEnter(const StateId&, TimePoint) {}

  // 状态退出通知回调
  virtual void onStateExit(const StateId&, TimePoint) {}

  // 状态转移成功执行通知回调
  virtual void onTransition(const TransitionRecord&) {}

  // 状态转移被守卫或拦截器拒绝通知回调
  virtual void onTransitionRejected(const TransitionRecord&) {}

  // 协作式抢占开始通知回调
  virtual void onPreemptStart(const StateId&,
                              const StateId&,
                              const std::string&) {}

  // 状态驻留或抢占超时通知回调
  virtual void onTimeout(const StateId&, Duration) {}

  // 状态机运行时错误通知回调（注意：可能由外部线程调用 postEvent、postEventIfCurrent 或 switchTask/switchTaskAsync 时并发触发，实现类需保证线程安全）
  virtual void onError(ErrorCode, const std::string&) {}
};

// 转移前置拦截决策结构体
struct InterceptDecision {
  // 是否允许本次转移继续执行
  bool allow{true};

  // 拒绝放行时的原因描述
  std::string reject_reason;

  // 默认构造函数
  InterceptDecision() = default;

  // 参数化构造函数，兼容 C++14 花括号初始化
  InterceptDecision(bool allow_val, std::string reason_val = "")
      : allow(allow_val), reject_reason(std::move(reason_val)) {}
};

// 状态转移前置拦截器接口（用于安全联锁、权限校验与全局审计）
class ITransitionInterceptor {
 public:
  // 虚析构函数
  virtual ~ITransitionInterceptor() = default;

  // 在执行状态转移前进行拦截裁决
  virtual InterceptDecision beforeTransition(const TransitionRule& rule,
                                             const StateContext& ctx,
                                             const Event& event) = 0;
};

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
