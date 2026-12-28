#include "easy_sm/core/state_context.hpp"

#include <utility>

namespace easy_sm {
namespace core {

// 默认构造函数
StateContext::StateContext() : StateContext(StateContextInit()) {}

// 使用初始化参数结构体构造上下文，并自动补全空依赖指针
StateContext::StateContext(StateContextInit init) : init_(std::move(init)) {
  if (!init_.root_blackboard) {
    init_.root_blackboard = Blackboard::createRoot();
  }
  if (!init_.local_blackboard) {
    init_.local_blackboard = init_.root_blackboard;
  }
  if (!init_.clock) {
    init_.clock = std::make_shared<SteadyClock>();
  }
  if (!init_.logger) {
    init_.logger = std::make_shared<NullLogger>();
  }
}

// 投递事件到状态机
ErrorCode StateContext::postEvent(const Event& event) {
  const std::shared_ptr<IStateContextSink> sink = init_.sink.lock();
  if (!sink) {
    return ErrorCode::NotStarted;
  }
  if (event.timestamp == TimePoint()) {
    // 补全空时间戳
    Event stamped_event = event;
    stamped_event.timestamp = init_.clock->now();
    return sink->postEvent(stamped_event);
  }
  return sink->postEvent(event);
}

// 按事件标识与优先级构造并投递事件
ErrorCode StateContext::postEvent(const EventId& event_id, EventPriority prio) {
  const std::string src =
      init_.state_id.empty() ? std::string("state") : ("state:" + init_.state_id);
  return postEvent(Event::make(event_id, prio, src));
}

// 仅当指定执行世代仍活跃时才投递事件
bool StateContext::postEventIfCurrent(ExecutionEpoch epoch, const Event& event) {
  if (epoch == 0) {
    return false;
  }
  const std::shared_ptr<IStateContextSink> sink = init_.sink.lock();
  if (!sink) {
    return false;
  }
  if (event.timestamp == TimePoint()) {
    // 补全空时间戳
    Event stamped_event = event;
    stamped_event.timestamp = init_.clock->now();
    return sink->postEventIfCurrent(epoch, stamped_event);
  }
  return sink->postEventIfCurrent(epoch, event);
}

// 按事件标识与优先级构造事件，仅当指定世代仍活跃时投递
bool StateContext::postEventIfCurrent(ExecutionEpoch epoch,
                                      const EventId& event_id,
                                      EventPriority prio) {
  // 构造带状态标识前缀的事件来源字符串
  const std::string src =
      init_.state_id.empty() ? std::string("state") : ("state:" + init_.state_id);
  return postEventIfCurrent(epoch, Event::make(event_id, prio, src));
}

// 获取全局根黑板可变引用
Blackboard& StateContext::blackboard() {
  return *init_.root_blackboard;
}

// 获取全局根黑板只读引用
const Blackboard& StateContext::blackboard() const {
  return *init_.root_blackboard;
}

// 获取当前状态局部黑板可变引用
Blackboard& StateContext::localBlackboard() {
  return *init_.local_blackboard;
}

// 获取当前状态局部黑板只读引用
const Blackboard& StateContext::localBlackboard() const {
  return *init_.local_blackboard;
}

// 获取当前状态协作式取消令牌
CancelToken StateContext::cancelToken() const {
  return init_.cancel_token;
}

// 获取当前状态实例执行世代号
ExecutionEpoch StateContext::epoch() const noexcept {
  return init_.epoch;
}

// 获取当前状态唯一标识
const StateId& StateContext::stateId() const noexcept {
  return init_.state_id;
}

// 获取当前从根到叶子的活跃状态路径
const std::vector<StateId>& StateContext::activeStatePath() const noexcept {
  return init_.active_state_path;
}

// 获取触发本次回调的事件指针
const Event* StateContext::triggerEvent() const noexcept {
  return init_.trigger_event.get();
}

// 获取当前时钟时间点
TimePoint StateContext::now() const {
  return init_.clock->now();
}

// 计算当前状态已驻留的持续时间
Duration StateContext::timeInState() const {
  const TimePoint current = now();
  return (current >= init_.enter_time) ? (current - init_.enter_time)
                                       : Duration::zero();
}

// 获取当前日志接口引用
ILogger& StateContext::logger() const {
  return *init_.logger;
}

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
