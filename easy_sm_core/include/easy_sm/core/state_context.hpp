#pragma once

#include <memory>
#include <string>
#include <vector>

#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/cancel_token.hpp"
#include "easy_sm/core/clock.hpp"
#include "easy_sm/core/event.hpp"
#include "easy_sm/core/logger.hpp"
#include "easy_sm/core/types.hpp"

namespace easy_sm {
namespace core {

// 状态上下文事件投递接收端抽象接口，用于解耦 StateContext 与 StateMachine 引擎
class IStateContextSink {
 public:
  // 虚析构函数
  virtual ~IStateContextSink() = default;

  // 投递事件到状态机事件队列
  virtual ErrorCode postEvent(const Event& event) = 0;

  // 仅当指定执行世代号仍处于活跃栈中时才投递事件
  virtual bool postEventIfCurrent(ExecutionEpoch epoch, const Event& event) = 0;
};

// StateContext 构造初始化参数聚合体
struct StateContextInit {
  // 默认构造函数
  StateContextInit() = default;

  // 指向所属状态机事件投递接收端的弱引用
  std::weak_ptr<IStateContextSink> sink;

  // 全局根黑板共享指针
  std::shared_ptr<Blackboard> root_blackboard;

  // 当前状态局部作用域黑板共享指针
  std::shared_ptr<Blackboard> local_blackboard;

  // 当前状态关联的协作式取消令牌
  CancelToken cancel_token;

  // 当前状态实例对应的执行世代号
  ExecutionEpoch epoch{0};

  // 当前状态唯一标识
  StateId state_id;

  // 从根到当前活跃状态的路径列表
  std::vector<StateId> active_state_path;

  // 触发本次进入或转移的事件只读指针（初始启动时可能为空）
  std::shared_ptr<const Event> trigger_event;

  // 进入当前状态的时间点
  TimePoint enter_time{};

  // 运行时时钟接口指针
  std::shared_ptr<IClock> clock;

  // 运行时日志接口指针
  std::shared_ptr<ILogger> logger;
};

// 注入给状态生命周期回调的统一执行上下文（支持安全值拷贝到异步回调中）
class StateContext {
 public:
  // 默认构造函数，使用兜底根黑板、系统时钟与空日志器
  StateContext();

  // 使用初始化参数结构体构造上下文，并自动补全空依赖指针
  explicit StateContext(StateContextInit init);

  // 投递事件到状态机（重入安全，仅入队不递归执行转移）
  ErrorCode postEvent(const Event& event);

  // 按事件标识与优先级构造并投递事件
  ErrorCode postEvent(const EventId& event_id,
                      EventPriority prio = EventPriority::Normal);

  // 仅当指定执行世代仍活跃时才投递事件（异步回调防串扰核心接口）
  bool postEventIfCurrent(ExecutionEpoch epoch, const Event& event);

  // 按事件标识与优先级构造事件，仅当指定世代仍活跃时投递
  bool postEventIfCurrent(ExecutionEpoch epoch,
                          const EventId& event_id,
                          EventPriority prio = EventPriority::Normal);  // 事件调度优先级

  // 获取全局根黑板可变引用
  Blackboard& blackboard();

  // 获取全局根黑板只读引用
  const Blackboard& blackboard() const;

  // 获取当前状态局部黑板可变引用
  Blackboard& localBlackboard();

  // 获取当前状态局部黑板只读引用
  const Blackboard& localBlackboard() const;

  // 获取当前状态协作式取消令牌
  CancelToken cancelToken() const;

  // 获取当前状态实例执行世代号
  ExecutionEpoch epoch() const noexcept;

  // 获取当前状态唯一标识
  const StateId& stateId() const noexcept;

  // 获取当前从根到叶子的活跃状态路径
  const std::vector<StateId>& activeStatePath() const noexcept;

  // 获取触发本次回调的事件指针（无触发事件时返回 nullptr）
  const Event* triggerEvent() const noexcept;

  // 获取当前时钟时间点
  TimePoint now() const;

  // 计算当前状态已驻留的持续时间
  Duration timeInState() const;

  // 获取当前日志接口引用
  ILogger& logger() const;

 private:
  // 内部保存的标准化上下文状态数据
  StateContextInit init_;
};

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
