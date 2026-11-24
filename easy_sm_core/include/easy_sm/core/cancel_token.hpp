#pragma once

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

#include "easy_sm/core/types.hpp"

namespace easy_sm {
namespace core {

class CancelSource;

// 协作式取消令牌，可安全跨线程拷贝传递并查询或订阅取消信号
class CancelToken {
 public:
  // 取消通知回调函数类型
  using CancelCallback = std::function<void()>;

  // 默认构造函数，生成永不取消的空令牌
  CancelToken() = default;

  // 查询当前令牌是否已被取消
  bool isCancelled() const noexcept;

  // 获取令牌绑定的执行世代号
  ExecutionEpoch epoch() const noexcept;

  // 注册取消回调，若令牌已取消则立即同步执行一次
  void onCancel(CancelCallback cb) const;

 private:
  // 允许 CancelSource 访问内部共享状态
  friend class CancelSource;

  // 跨 CancelSource 与 CancelToken 共享的线程安全状态体
  struct SharedState {
    // 使用指定执行世代号构造共享状态
    explicit SharedState(ExecutionEpoch init_epoch) : epoch(init_epoch) {}

    // 取消标志原子变量
    std::atomic<bool> cancelled{false};

    // 关联的状态执行世代号
    ExecutionEpoch epoch{0};

    // 保护回调列表注册与提取的互斥锁
    std::mutex mutex;

    // 待执行的取消回调函数列表
    std::vector<CancelCallback> callbacks;
  };

  // 由共享状态指针构造令牌的私有构造函数
  explicit CancelToken(std::shared_ptr<SharedState> state);

  // 指向共享取消状态的智能指针
  std::shared_ptr<SharedState> state_;
};

// 协作式取消源，由状态机活跃帧独占持有以触发取消信号
class CancelSource {
 public:
  // 使用指定执行世代号创建取消源
  explicit CancelSource(ExecutionEpoch epoch);

  // 禁用拷贝构造以保证取消所有权语义清晰
  CancelSource(const CancelSource&) = delete;

  // 禁用拷贝赋值以保证取消所有权语义清晰
  CancelSource& operator=(const CancelSource&) = delete;

  // 默认移动构造函数
  CancelSource(CancelSource&&) noexcept = default;

  // 默认移动赋值运算符
  CancelSource& operator=(CancelSource&&) noexcept = default;

  // 派生与本取消源关联的只读取消令牌
  CancelToken token() const;

  // 触发取消信号并执行所有已注册的取消回调（幂等且线程安全）
  void cancel();

  // 查询本取消源是否已触发取消
  bool isCancelled() const noexcept;

 private:
  // 指向内部共享取消状态的智能指针
  std::shared_ptr<CancelToken::SharedState> state_;
};

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
