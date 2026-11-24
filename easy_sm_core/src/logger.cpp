#include "easy_sm/core/logger.hpp"

#include <iostream>

namespace easy_sm {
namespace core {

// 空操作调试日志输出
void NullLogger::debug(const std::string&) {}

// 空操作常规信息日志输出
void NullLogger::info(const std::string&) {}

// 空操作警告日志输出
void NullLogger::warn(const std::string&) {}

// 空操作错误日志输出
void NullLogger::error(const std::string&) {}

// 构造控制台日志器并设置最低输出级别
ConsoleLogger::ConsoleLogger(LogLevel min_level) : min_level_(min_level) {}

// 动态调整最低输出日志级别
void ConsoleLogger::setLevel(LogLevel level) {
  // 锁定互斥锁后更新日志级别阈值
  std::lock_guard<std::mutex> lock(mutex_);
  min_level_ = level;
}

// 获取当前最低输出日志级别
LogLevel ConsoleLogger::level() const {
  // 锁定互斥锁后读取日志级别阈值
  std::lock_guard<std::mutex> lock(mutex_);
  return min_level_;
}

// 输出调试级别日志到标准输出
void ConsoleLogger::debug(const std::string& msg) {
  // 锁定互斥锁确保多线程输出不会交错
  std::lock_guard<std::mutex> lock(mutex_);
  if (static_cast<std::uint8_t>(min_level_) <=
      static_cast<std::uint8_t>(LogLevel::Debug)) {
    std::cout << "[DEBUG] " << msg << '\n';
  }
}

// 输出常规信息级别日志到标准输出
void ConsoleLogger::info(const std::string& msg) {
  // 锁定互斥锁确保多线程输出不会交错
  std::lock_guard<std::mutex> lock(mutex_);
  if (static_cast<std::uint8_t>(min_level_) <=
      static_cast<std::uint8_t>(LogLevel::Info)) {
    std::cout << "[INFO] " << msg << '\n';
  }
}

// 输出警告级别日志到标准错误输出
void ConsoleLogger::warn(const std::string& msg) {
  // 锁定互斥锁确保多线程输出不会交错
  std::lock_guard<std::mutex> lock(mutex_);
  if (static_cast<std::uint8_t>(min_level_) <=
      static_cast<std::uint8_t>(LogLevel::Warn)) {
    std::cerr << "[WARN] " << msg << '\n';
  }
}

// 输出错误级别日志到标准错误输出
void ConsoleLogger::error(const std::string& msg) {
  // 锁定互斥锁确保多线程输出不会交错
  std::lock_guard<std::mutex> lock(mutex_);
  if (static_cast<std::uint8_t>(min_level_) <=
      static_cast<std::uint8_t>(LogLevel::Error)) {
    std::cerr << "[ERROR] " << msg << '\n';
  }
}

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
