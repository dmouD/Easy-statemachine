#pragma once

#include <chrono>
#include <functional>
#include <string>
#include <utility>

#include "easy_sm/core/event.hpp"
#include "easy_sm/core/state_context.hpp"
#include "easy_sm/core/types.hpp"

namespace easy_sm {
namespace core {

// 状态转移守卫函数类型，返回 false 时拒绝转移
using GuardFn = std::function<bool(const StateContext&, const Event&)>;

// 状态转移动作函数类型，在退出源状态之后、进入目标状态之前执行
using TransitionActionFn = std::function<void(StateContext&, const Event&)>;

// 状态转移规则描述结构体
struct TransitionRule {
  // 源状态唯一标识（通配符 "*" 表示全局抢占转移规则）
  StateId from;

  // 触发本次转移的事件标识
  EventId event;

  // 目标状态唯一标识（Internal 内部转移时可留空）
  StateId to;

  // 转移语义类型（外部、内部或局部转移）
  TransitionKind kind{TransitionKind::External};

  // 可选转移守卫条件函数
  GuardFn guard;

  // 可选转移动作函数
  TransitionActionFn action;

  // 同源同事件多条规则的匹配优先级（数值越大越优先）
  int priority{0};

  // 转移规则可读描述（用于图导出与审计日志）
  std::string description;

  // 默认构造函数
  TransitionRule() = default;

  // 参数化构造函数，兼容 C++14 花括号初始化与构造传参
  TransitionRule(StateId from_state,
                 EventId event_id,
                 StateId to_state,
                 TransitionKind transition_kind = TransitionKind::External,  // 状态转移语义类型
                 GuardFn guard_fn = nullptr,
                 TransitionActionFn action_fn = nullptr,
                 int rule_priority = 0,  // 规则匹配优先级
                 std::string desc = "")  // 转移规则可读描述
      : from(std::move(from_state)),
        event(std::move(event_id)),
        to(std::move(to_state)),
        kind(transition_kind),
        guard(std::move(guard_fn)),
        action(std::move(action_fn)),
        priority(rule_priority),
        description(std::move(desc)) {}
};

// 单个状态节点的运行时配置参数结构体
struct StateConfig {
  // 状态驻留超时时长（大于零时启用超时自动事件触发）
  Duration timeout{Duration::zero()};

  // 协作式抢占异步清理阶段最大宽限时长
  Duration preempt_timeout{std::chrono::seconds(5)};

  // 进入状态时是否自动派生局部作用域黑板
  bool isolate_local_blackboard{true};

  // 默认构造函数
  StateConfig() = default;

  // 参数化构造函数，兼容 C++14 花括号初始化
  StateConfig(Duration timeout_val,
              Duration preempt_timeout_val = std::chrono::seconds(5),
              bool isolate_bb = true)  // 是否派生局部作用域黑板
      : timeout(timeout_val),
        preempt_timeout(preempt_timeout_val),
        isolate_local_blackboard(isolate_bb) {}
};

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
