#pragma once

#include <mutex>

#include "easy_sm/core/types.hpp"

namespace easy_sm {
namespace core {

// 抽象时钟接口，用于解耦系统时钟、仿真时钟与单元测试模拟时钟
class IClock {
 public:
  // 虚析构函数
  virtual ~IClock() = default;

  // 获取当前时间点
  virtual TimePoint now() const = 0;
};

// 基于 std::chrono::steady_clock 的默认单调时钟实现
class SteadyClock : public IClock {
 public:
  // 获取当前系统单调时间点
  TimePoint now() const override;
};

// 线程安全的可控模拟时钟，用于单元测试与离线时间推进验证
class MockClock : public IClock {
 public:
  // 使用指定初始时间点构造模拟时钟
  explicit MockClock(TimePoint initial_time = TimePoint());

  // 获取当前模拟时间点
  TimePoint now() const override;

  // 将当前模拟时间向前推进指定间隔
  void advance(Duration dt);

  // 直接设置当前模拟时间点
  void setNow(TimePoint time);

 private:
  // 保护模拟时间读写的一致性互斥锁
  mutable std::mutex mutex_;

  // 当前记录的模拟时间点
  TimePoint now_;
};

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
