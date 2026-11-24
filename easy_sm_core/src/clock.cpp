#include "easy_sm/core/clock.hpp"

namespace easy_sm {
namespace core {

// 获取当前系统单调时间点
TimePoint SteadyClock::now() const {
  return std::chrono::steady_clock::now();
}

// 使用指定初始时间点构造模拟时钟
MockClock::MockClock(TimePoint initial_time) : now_(initial_time) {}

// 获取当前模拟时间点
TimePoint MockClock::now() const {
  // 锁定互斥锁后读取模拟时间
  std::lock_guard<std::mutex> lock(mutex_);
  return now_;
}

// 将当前模拟时间向前推进指定间隔
void MockClock::advance(Duration dt) {
  // 锁定互斥锁后累加时间增量
  std::lock_guard<std::mutex> lock(mutex_);
  now_ += dt;
}

// 直接设置当前模拟时间点
void MockClock::setNow(TimePoint time) {
  // 锁定互斥锁后更新模拟时间
  std::lock_guard<std::mutex> lock(mutex_);
  now_ = time;
}

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
