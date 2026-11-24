#include "easy_sm/core/builder.hpp"

#include <unordered_map>
#include <utility>

namespace easy_sm {
namespace core {

namespace {

// 写入校验错误信息到可选输出字符串指针
void setErrorMessage(std::string* error_msg, const std::string& msg) {
  if (error_msg != nullptr) {
    *error_msg = msg;
  }
}

}  // 结束匿名命名空间

// 使用运行配置选项构造流式装配器
StateMachineBuilder::StateMachineBuilder(StateMachineOptions opts)
    : options_(std::move(opts)) {}

// 注册普通状态或复合状态实例
StateMachineBuilder& StateMachineBuilder::addState(std::shared_ptr<IState> state,
                                                   const StateId& parent,
                                                   const StateConfig& cfg) {
  // 标准化状态构建规格条目
  StateMachine::StateSpec spec;
  spec.state = std::move(state);
  spec.parent = parent.empty() ? StateId(builtin::kRootStateId) : parent;
  spec.config = cfg;
  states_.push_back(std::move(spec));
  return *this;
}

// 快捷创建并注册基于 Lambda 回调的状态节点
StateMachineBuilder& StateMachineBuilder::addLambdaState(
    const StateId& id,
    std::function<void(LambdaState&)> configure,
    const StateId& parent,
    const StateConfig& cfg) {
  // 创建 Lambda 状态实例并执行用户配置回调
  std::shared_ptr<LambdaState> state = std::make_shared<LambdaState>(id);
  if (configure) {
    configure(*state);
  }
  return addState(std::move(state), parent, cfg);
}

// 快捷创建并注册复合状态节点
StateMachineBuilder& StateMachineBuilder::addCompositeState(
    const StateId& id,
    const StateId& initial_child,
    HistoryMode history,
    const StateId& parent,
    const StateConfig& cfg) {
  // 创建复合状态实例并注入初始子状态与历史模式
  std::shared_ptr<CompositeState> state =
      std::make_shared<CompositeState>(id, initial_child, history);
  return addState(std::move(state), parent, cfg);
}

// 设置状态机启动时进入的顶层初始状态唯一标识
StateMachineBuilder& StateMachineBuilder::setInitialState(
    const StateId& state_id) {
  initial_state_ = state_id;
  return *this;
}

// 添加完整描述的状态转移规则
StateMachineBuilder& StateMachineBuilder::addTransition(
    const TransitionRule& rule) {
  transitions_.push_back(rule);
  return *this;
}

// 便捷添加标准外部状态转移规则
StateMachineBuilder& StateMachineBuilder::addTransition(
    const StateId& from,
    const EventId& event,
    const StateId& to,
    GuardFn guard,
    TransitionActionFn action) {
  // 构造外部转移规则并写入规则列表
  TransitionRule rule(from, event, to, TransitionKind::External,
                      std::move(guard), std::move(action), 0, "");
  transitions_.push_back(std::move(rule));
  return *this;
}

// 快捷添加任务成功完成后的自动流转规则
StateMachineBuilder& StateMachineBuilder::onDone(const StateId& from,
                                                 const StateId& to,
                                                 GuardFn guard,
                                                 TransitionActionFn action) {
  return addTransition(from, builtin::kEventStateSucceeded, to,
                       std::move(guard), std::move(action));
}

// 快捷添加任务执行失败后的自动流转规则
StateMachineBuilder& StateMachineBuilder::onFail(const StateId& from,
                                                 const StateId& to,
                                                 GuardFn guard,
                                                 TransitionActionFn action) {
  return addTransition(from, builtin::kEventStateFailed, to,
                       std::move(guard), std::move(action));
}

// 快捷添加状态驻留超时后的自动流转规则
StateMachineBuilder& StateMachineBuilder::onTimeout(const StateId& from,
                                                    const StateId& to,
                                                    GuardFn guard,
                                                    TransitionActionFn action) {
  return addTransition(from, builtin::kEventStateTimeout, to,
                       std::move(guard), std::move(action));
}

// 添加匹配任意当前状态的全局抢占转移规则
StateMachineBuilder& StateMachineBuilder::addGlobalTransition(
    const EventId& event,
    const StateId& to,
    GuardFn guard,
    TransitionActionFn action,
    int priority) {
  // 构造以通配符 "*" 为源状态的全局转移规则
  TransitionRule rule("*", event, to, TransitionKind::External,
                      std::move(guard), std::move(action), priority, "");
  transitions_.push_back(std::move(rule));
  return *this;
}

// 预注册只读状态机观测钩子
StateMachineBuilder& StateMachineBuilder::addObserver(
    std::shared_ptr<IStateMachineObserver> observer) {
  if (observer) {
    observers_.push_back(std::move(observer));
  }
  return *this;
}

// 预注册状态转移前置拦截器
StateMachineBuilder& StateMachineBuilder::addInterceptor(
    std::shared_ptr<ITransitionInterceptor> interceptor) {
  if (interceptor) {
    interceptors_.push_back(std::move(interceptor));
  }
  return *this;
}

// 校验状态树完整性、层次无环性、初始子状态归属及转移规则合法性
ErrorCode StateMachineBuilder::validate(std::string* error_msg) const {
  setErrorMessage(error_msg, "");

  if (options_.max_event_queue_size == 0) {
    setErrorMessage(error_msg, "max_event_queue_size must be greater than 0");
    return ErrorCode::InvalidArgument;
  }

  if (states_.empty()) {
    setErrorMessage(error_msg, "No states registered in StateMachineBuilder");
    return ErrorCode::StateNotFound;
  }

  // 构建状态唯一标识到节点规格的索引表，同时检查空指针、保留标识与重复注册
  std::unordered_map<StateId, const StateMachine::StateSpec*> state_map;
  state_map.reserve(states_.size());
  for (std::size_t i = 0; i < states_.size(); ++i) {
    // 当前待检查的状态构建规格
    const StateMachine::StateSpec& spec = states_[i];
    if (!spec.state) {
      setErrorMessage(error_msg, "Null IState pointer registered");
      return ErrorCode::InvalidArgument;
    }

    // 当前状态的唯一标识
    const StateId& id = spec.state->id();
    if (id.empty()) {
      setErrorMessage(error_msg, "State id must not be empty");
      return ErrorCode::InvalidArgument;
    }
    if (id == builtin::kRootStateId || id == "*") {
      setErrorMessage(error_msg, "Reserved state id cannot be registered: " + id);
      return ErrorCode::InvalidArgument;
    }
    if (spec.parent == "*") {
      setErrorMessage(error_msg, "Invalid parent '*' for state: " + id);
      return ErrorCode::InvalidHierarchy;
    }
    if (spec.config.timeout < Duration::zero() ||
        spec.config.preempt_timeout < Duration::zero()) {
      setErrorMessage(error_msg,
                      "Negative timeout configuration on state: " + id);
      return ErrorCode::InvalidArgument;
    }
    if (state_map.find(id) != state_map.end()) {
      setErrorMessage(error_msg, "Duplicate state id: " + id);
      return ErrorCode::DuplicateState;
    }
    state_map[id] = &spec;
  }

  // 校验顶层初始状态是否已配置且存在于状态表中
  if (initial_state_.empty()) {
    setErrorMessage(error_msg, "Initial state is not set");
    return ErrorCode::InvalidArgument;
  }
  if (state_map.find(initial_state_) == state_map.end()) {
    setErrorMessage(error_msg,
                    "Initial state not found: " + initial_state_);
    return ErrorCode::StateNotFound;
  }

  // 校验父节点存在性与复合属性约束
  for (std::size_t i = 0; i < states_.size(); ++i) {
    const StateMachine::StateSpec& spec = states_[i];
    const StateId& id = spec.state->id();
    if (spec.parent == builtin::kRootStateId) {
      continue;
    }
    if (spec.parent == id) {
      setErrorMessage(error_msg, "State cannot be its own parent: " + id);
      return ErrorCode::InvalidHierarchy;
    }
    const std::unordered_map<StateId, const StateMachine::StateSpec*>::
        const_iterator parent_it = state_map.find(spec.parent);
    if (parent_it == state_map.end()) {
      setErrorMessage(error_msg,
                      "Parent state not found for '" + id + "': " + spec.parent);
      return ErrorCode::InvalidHierarchy;
    }
    if (!parent_it->second->state->isComposite()) {
      setErrorMessage(
          error_msg,
          "Parent state '" + spec.parent + "' is not a CompositeState");
      return ErrorCode::InvalidHierarchy;
    }
  }

  // 使用三色标记法检测父指针链中是否存在层次环路（0 未访问，1 访问中，2 已完成）
  std::unordered_map<StateId, int> visit_state;
  visit_state.reserve(states_.size());
  for (std::size_t i = 0; i < states_.size(); ++i) {
    const StateId& start_id = states_[i].state->id();
    if (visit_state[start_id] == 2) {
      continue;
    }
    // 沿当前状态向根节点追踪的游标路径
    std::vector<StateId> chain;
    StateId curr = start_id;
    while (!curr.empty() && curr != builtin::kRootStateId) {
      // 当前状态的三色访问标记
      const int mark = visit_state[curr];
      if (mark == 2) {
        break;
      }
      if (mark == 1) {
        setErrorMessage(error_msg,
                        "Hierarchy cycle detected involving state: " + curr);
        return ErrorCode::InvalidHierarchy;
      }
      visit_state[curr] = 1;
      chain.push_back(curr);
      curr = state_map[curr]->parent;
    }
    for (std::size_t j = 0; j < chain.size(); ++j) {
      visit_state[chain[j]] = 2;
    }
  }

  // 校验所有复合状态的默认初始子状态是否合法且归属于该复合状态
  for (std::size_t i = 0; i < states_.size(); ++i) {
    const StateMachine::StateSpec& spec = states_[i];
    if (!spec.state->isComposite()) {
      continue;
    }
    const CompositeState* comp =
        dynamic_cast<const CompositeState*>(spec.state.get());
    if (comp == nullptr) {
      setErrorMessage(error_msg,
                      "Composite state does not derive from CompositeState: " +
                          spec.state->id());
      return ErrorCode::InvalidHierarchy;
    }
    const StateId& init_child = comp->initialChild();
    if (init_child.empty()) {
      setErrorMessage(error_msg,
                      "Composite state missing initial_child: " + comp->id());
      return ErrorCode::InvalidHierarchy;
    }
    const std::unordered_map<StateId, const StateMachine::StateSpec*>::
        const_iterator child_it = state_map.find(init_child);
    if (child_it == state_map.end()) {
      setErrorMessage(error_msg,
                      "Composite initial_child not found: " + init_child);
      return ErrorCode::InvalidHierarchy;
    }
    if (child_it->second->parent != comp->id()) {
      setErrorMessage(error_msg,
                      "Composite '" + comp->id() + "' initial_child '" +
                          init_child + "' has mismatched parent '" +
                          child_it->second->parent + "'");
      return ErrorCode::InvalidHierarchy;
    }
  }

  // 校验所有转移规则的源状态、事件标识、目标状态与语义类型一致性
  for (std::size_t i = 0; i < transitions_.size(); ++i) {
    // 当前待校验的转移规则
    const TransitionRule& rule = transitions_[i];
    if (rule.event.empty()) {
      setErrorMessage(error_msg, "Transition rule event must not be empty");
      return ErrorCode::InvalidArgument;
    }
    if (rule.from.empty()) {
      setErrorMessage(error_msg,
                      "Transition rule 'from' state must not be empty");
      return ErrorCode::InvalidArgument;
    }
    if (rule.from != "*" && state_map.find(rule.from) == state_map.end()) {
      setErrorMessage(error_msg,
                      "Transition 'from' state not found: " + rule.from);
      return ErrorCode::StateNotFound;
    }

    if (rule.kind == TransitionKind::Internal) {
      if (!rule.to.empty() && rule.to != rule.from) {
        setErrorMessage(error_msg,
                        "Internal transition target must be empty or equal to source");
        return ErrorCode::InvalidArgument;
      }
    } else {
      if (rule.to.empty()) {
        setErrorMessage(error_msg,
                        "External/Local transition target must not be empty");
        return ErrorCode::InvalidArgument;
      }
      if (state_map.find(rule.to) == state_map.end()) {
        setErrorMessage(error_msg,
                        "Transition 'to' state not found: " + rule.to);
        return ErrorCode::StateNotFound;
      }
    }
  }

  return ErrorCode::Ok;
}

// 执行拓扑校验并构建状态机核心引擎实例
std::unique_ptr<StateMachine> StateMachineBuilder::build() {
  // 接收拓扑校验失败详情的字符串
  std::string err;
  const ErrorCode code = validate(&err);
  if (code != ErrorCode::Ok) {
    if (options_.logger) {
      options_.logger->error("StateMachineBuilder validation failed: " + err);
    }
    return std::unique_ptr<StateMachine>();
  }

  // 构造传给状态机私有构造函数的完整构建蓝图
  StateMachine::BuildSpec spec;
  spec.options = options_;
  if (!spec.options.clock) {
    spec.options.clock = std::make_shared<SteadyClock>();
  }
  if (!spec.options.logger) {
    spec.options.logger = std::make_shared<NullLogger>();
  }
  if (!spec.options.blackboard) {
    spec.options.blackboard = Blackboard::createRoot();
  }
  spec.initial_state = initial_state_;
  spec.states = states_;
  spec.transitions = transitions_;
  spec.observers = observers_;
  spec.interceptors = interceptors_;

  // 通过友元权限调用 StateMachine 私有构造函数返回独占指针
  return std::unique_ptr<StateMachine>(new StateMachine(std::move(spec)));
}

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
