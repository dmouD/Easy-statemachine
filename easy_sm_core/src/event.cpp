#include "easy_sm/core/event.hpp"

#include <utility>

namespace easy_sm {
namespace core {

// 显式全参数构造函数
Event::Event(EventId event_id,
             EventPriority prio,
             std::string src,
             std::shared_ptr<Blackboard> data,
             TimePoint ts)
    : id(std::move(event_id)),
      priority(prio),
      source(std::move(src)),
      payload(std::move(data)),
      timestamp(ts) {}

// 便捷构造事件的静态工厂方法
Event Event::make(const EventId& id,
                  EventPriority prio,
                  const std::string& source,
                  std::shared_ptr<Blackboard> payload) {
  return Event(id, prio, source, std::move(payload), TimePoint());
}

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
