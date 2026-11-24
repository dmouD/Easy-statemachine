#pragma once

#include <memory>
#include <string>

#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/types.hpp"

namespace easy_sm {
namespace core {

// 状态机调度事件结构体，包含事件标识、优先级、来源、负载黑板与时间戳
struct Event {
  // 事件唯一标识名称
  EventId id;

  // 事件调度优先级（默认普通优先级）
  EventPriority priority{EventPriority::Normal};

  // 事件来源标识（例如 ros_service 或 state:patrol）
  std::string source;

  // 可选强类型参数包黑板指针
  std::shared_ptr<Blackboard> payload;

  // 事件产生时的单调时钟时间戳
  TimePoint timestamp{};

  // 默认构造函数
  Event() = default;

  // 显式全参数构造函数，防止字符串隐式转换导致 postEvent 重载二义性
  explicit Event(EventId event_id,
                 EventPriority prio = EventPriority::Normal,
                 std::string src = "",  // 事件来源标识
                 std::shared_ptr<Blackboard> data = nullptr,
                 TimePoint ts = TimePoint());  // 事件产生时间戳

  // 便捷构造事件的静态工厂方法
  static Event make(const EventId& id,
                    EventPriority prio = EventPriority::Normal,
                    const std::string& source = "",
                    std::shared_ptr<Blackboard> payload = nullptr);
};

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
