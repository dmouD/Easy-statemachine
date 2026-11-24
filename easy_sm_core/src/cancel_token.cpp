#include "easy_sm/core/cancel_token.hpp"

#include <utility>

namespace easy_sm {
namespace core {

// 由共享状态指针构造取消令牌
CancelToken::CancelToken(std::shared_ptr<SharedState> state)
    : state_(std::move(state)) {}

// 查询当前令牌是否已被取消
bool CancelToken::isCancelled() const noexcept {
  return state_ ? state_->cancelled.load(std::memory_order_acquire) : false;
}

// 获取令牌绑定的执行世代号
ExecutionEpoch CancelToken::epoch() const noexcept {
  return state_ ? state_->epoch : 0;
}

// 注册取消回调，若令牌已取消则立即同步执行一次
void CancelToken::onCancel(CancelCallback cb) const {
  if (!state_ || !cb) {
    return;
  }

  // 标记是否需要在锁外立即同步调用回调
  bool invoke_now = false;
  {
    // 持锁检查取消状态并与回调注册串行化，防止竞态漏触发
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->cancelled.load(std::memory_order_acquire)) {
      invoke_now = true;
    } else {
      state_->callbacks.push_back(std::move(cb));
    }
  }

  // 在锁外执行回调并隔离用户异常，避免死锁或中断调用方
  if (invoke_now) {
    try {
      cb();
    } catch (...) {
    }
  }
}

// 使用指定执行世代号创建取消源
CancelSource::CancelSource(ExecutionEpoch epoch)
    : state_(std::make_shared<CancelToken::SharedState>(epoch)) {}

// 派生与本取消源关联的只读取消令牌
CancelToken CancelSource::token() const {
  return CancelToken(state_);
}

// 触发取消信号并执行所有已注册的取消回调
void CancelSource::cancel() {
  if (!state_) {
    return;
  }

  // 暂存待执行回调列表以便在解锁后调用
  std::vector<CancelToken::CancelCallback> callbacks_to_run;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    // 若先前已经取消过则直接返回，保证幂等性
    if (state_->cancelled.exchange(true, std::memory_order_acq_rel)) {
      return;
    }
    callbacks_to_run.swap(state_->callbacks);
  }

  // 依次在锁外触发所有取消回调，单个回调抛异常不影响后续回调执行
  for (std::size_t i = 0; i < callbacks_to_run.size(); ++i) {
    if (callbacks_to_run[i]) {
      try {
        callbacks_to_run[i]();
      } catch (...) {
      }
    }
  }
}

// 查询本取消源是否已触发取消
bool CancelSource::isCancelled() const noexcept {
  return state_ ? state_->cancelled.load(std::memory_order_acquire) : false;
}

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
