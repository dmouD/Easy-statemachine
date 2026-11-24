#include "easy_sm/core/lambda_state.hpp"

#include <utility>

namespace easy_sm {
namespace core {

// 使用状态唯一标识构造快捷状态
LambdaState::LambdaState(StateId id) : StateBase(std::move(id)) {}

// 配置进入状态回调
LambdaState& LambdaState::onEnter(EnterFn fn) {
  enter_cb_ = std::move(fn);
  return *this;
}

// 配置周期更新回调
LambdaState& LambdaState::onUpdate(UpdateFn fn) {
  update_cb_ = std::move(fn);
  return *this;
}

// 配置退出状态回调
LambdaState& LambdaState::onExit(ExitFn fn) {
  exit_cb_ = std::move(fn);
  return *this;
}

// 配置动态抢占检查回调
LambdaState& LambdaState::preemptable(PreemptCheckFn fn) {
  preempt_check_cb_ = std::move(fn);
  return *this;
}

// 配置抢占请求响应回调
LambdaState& LambdaState::onPreemptRequested(PreemptReqFn fn) {
  preempt_req_cb_ = std::move(fn);
  return *this;
}

// 配置异步抢占清理回调
LambdaState& LambdaState::onPreemptUpdate(PreemptUpdateFn fn) {
  preempt_update_cb_ = std::move(fn);
  return *this;
}

// 查询当前是否允许被抢占
bool LambdaState::isPreemptable(const StateContext& ctx) const {
  if (preempt_check_cb_) {
    return preempt_check_cb_(ctx);
  }
  return StateBase::isPreemptable(ctx);
}

// 执行进入状态回调
void LambdaState::onEnter(StateContext& ctx) {
  if (enter_cb_) {
    enter_cb_(ctx);
  } else {
    StateBase::onEnter(ctx);
  }
}

// 执行周期更新回调
UpdateResult LambdaState::onUpdate(StateContext& ctx, Duration dt) {
  if (update_cb_) {
    return update_cb_(ctx, dt);
  }
  return StateBase::onUpdate(ctx, dt);
}

// 执行退出状态回调
void LambdaState::onExit(StateContext& ctx) {
  if (exit_cb_) {
    exit_cb_(ctx);
  } else {
    StateBase::onExit(ctx);
  }
}

// 执行抢占请求响应回调
PreemptAck LambdaState::onPreemptRequested(StateContext& ctx,
                                           const std::string& reason) {
  if (preempt_req_cb_) {
    return preempt_req_cb_(ctx, reason);
  }
  return StateBase::onPreemptRequested(ctx, reason);
}

// 执行异步抢占清理回调
PreemptCleanupStatus LambdaState::onPreemptUpdate(StateContext& ctx,
                                                  Duration dt) {
  if (preempt_update_cb_) {
    return preempt_update_cb_(ctx, dt);
  }
  return StateBase::onPreemptUpdate(ctx, dt);
}

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
