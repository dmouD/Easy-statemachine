#pragma once

#include <cstdint>
#include <mutex>
#include <string>

namespace easy_sm {
namespace core {

// 日志输出级别枚举
enum class LogLevel : std::uint8_t {
  // 调试级别
  Debug = 0,
  // 常规信息级别
  Info = 1,
  // 警告级别
  Warn = 2,
  // 错误级别
  Error = 3,
  // 关闭所有日志输出
  Off = 4
};

// 抽象日志接口，支持核心状态机与外部日志框架解耦
class ILogger {
 public:
  // 虚析构函数
  virtual ~ILogger() = default;

  // 输出调试级别日志
  virtual void debug(const std::string& msg) = 0;

  // 输出常规信息级别日志
  virtual void info(const std::string& msg) = 0;

  // 输出警告级别日志
  virtual void warn(const std::string& msg) = 0;

  // 输出错误级别日志
  virtual void error(const std::string& msg) = 0;
};

// 空日志实现，丢弃所有日志输出且无内存分配开销
class NullLogger : public ILogger {
 public:
  // 空操作调试日志输出
  void debug(const std::string& msg) override;

  // 空操作常规信息日志输出
  void info(const std::string& msg) override;

  // 空操作警告日志输出
  void warn(const std::string& msg) override;

  // 空操作错误日志输出
  void error(const std::string& msg) override;
};

// 线程安全的标准控制台日志实现
class ConsoleLogger : public ILogger {
 public:
  // 构造控制台日志器并设置最低输出级别
  explicit ConsoleLogger(LogLevel min_level = LogLevel::Debug);

  // 动态调整最低输出日志级别
  void setLevel(LogLevel level);

  // 获取当前最低输出日志级别
  LogLevel level() const;

  // 输出调试级别日志到标准输出
  void debug(const std::string& msg) override;

  // 输出常规信息级别日志到标准输出
  void info(const std::string& msg) override;

  // 输出警告级别日志到标准错误输出
  void warn(const std::string& msg) override;

  // 输出错误级别日志到标准错误输出
  void error(const std::string& msg) override;

 private:
  // 保护日志级别与流输出原子性的互斥锁
  mutable std::mutex mutex_;

  // 允许输出的最低日志级别阈值
  LogLevel min_level_;
};

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
