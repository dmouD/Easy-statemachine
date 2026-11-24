#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "easy_sm/core/hooks.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/state.hpp"
#include "easy_sm/core/state_machine.hpp"
#include "easy_sm/core/transition.hpp"
#include "easy_sm/core/types.hpp"

namespace easy_sm {
namespace core {

// 状态机流式装配器，提供状态注册、规则定义、拓扑校验与引擎构建能力
class StateMachineBuilder {
 public:
  // 使用运行配置选项构造流式装配器
  explicit StateMachineBuilder(
      StateMachineOptions opts = StateMachineOptions());

  // 注册普通状态或复合状态实例，可指定父状态标识与状态配置
  StateMachineBuilder& addState(std::shared_ptr<IState> state,
                                const StateId& parent = builtin::kRootStateId,
                                const StateConfig& cfg = StateConfig());

  // 快捷创建并注册基于 Lambda 回调的状态节点
  StateMachineBuilder& addLambdaState(
      const StateId& id,
      std::function<void(LambdaState&)> configure,
      const StateId& parent = builtin::kRootStateId,
      const StateConfig& cfg = StateConfig());

  // 快捷创建并注册包含初始子状态与历史恢复策略的复合状态节点
  StateMachineBuilder& addCompositeState(
      const StateId& id,
      const StateId& initial_child,
      HistoryMode history = HistoryMode::None,  // 复合状态历史恢复策略
      const StateId& parent = builtin::kRootStateId,
      const StateConfig& cfg = StateConfig());

  // 设置状态机启动时进入的顶层初始状态唯一标识
  StateMachineBuilder& setInitialState(const StateId& state_id);

  // 添加完整描述的状态转移规则
  StateMachineBuilder& addTransition(const TransitionRule& rule);

  // 便捷添加标准外部状态转移规则
  StateMachineBuilder& addTransition(const StateId& from,
                                     const EventId& event,
                                     const StateId& to,
                                     GuardFn guard = nullptr,
                                     TransitionActionFn action = nullptr);

  // 快捷添加任务成功完成后的自动流转规则
  StateMachineBuilder& onDone(const StateId& from,
                              const StateId& to,
                              GuardFn guard = nullptr,
                              TransitionActionFn action = nullptr);

  // 快捷添加任务执行失败后的自动流转规则
  StateMachineBuilder& onFail(const StateId& from,
                              const StateId& to,
                              GuardFn guard = nullptr,
                              TransitionActionFn action = nullptr);

  // 快捷添加状态驻留超时后的自动流转规则
  StateMachineBuilder& onTimeout(const StateId& from,
                                 const StateId& to,
                                 GuardFn guard = nullptr,
                                 TransitionActionFn action = nullptr);

  // 添加匹配任意当前状态的全局抢占转移规则
  StateMachineBuilder& addGlobalTransition(const EventId& event,
                                           const StateId& to,
                                           GuardFn guard = nullptr,
                                           TransitionActionFn action = nullptr,
                                           int priority = 0);  // 规则匹配优先级

  // 预注册只读状态机观测钩子
  StateMachineBuilder& addObserver(
      std::shared_ptr<IStateMachineObserver> observer);

  // 预注册状态转移前置拦截器
  StateMachineBuilder& addInterceptor(
      std::shared_ptr<ITransitionInterceptor> interceptor);

  // 校验状态树完整性、层次无环性、初始子状态归属及转移规则合法性
  ErrorCode validate(std::string* error_msg = nullptr) const;

  // 执行拓扑校验并构建状态机核心引擎实例（校验失败时返回空指针）
  std::unique_ptr<StateMachine> build();

 private:
  // 待构建状态机的运行配置选项
  StateMachineOptions options_;

  // 顶层初始状态唯一标识
  StateId initial_state_;

  // 已注册的状态构建规格列表
  std::vector<StateMachine::StateSpec> states_;

  // 已注册的状态转移规则列表
  std::vector<TransitionRule> transitions_;

  // 预注册的观测钩子列表
  std::vector<std::shared_ptr<IStateMachineObserver>> observers_;

  // 预注册的前置拦截器列表
  std::vector<std::shared_ptr<ITransitionInterceptor>> interceptors_;
};

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
