#pragma once

#include <functional>
#include <string>
#include <type_traits>

#include "easy_sm/core/state.hpp"
#include "easy_sm/core/state_context.hpp"
#include "easy_sm/core/types.hpp"

namespace easy_sm {
namespace core {

// 基于回调链式配置的轻量级快捷状态类，无需编写完整子类即可定义任务行为
class LambdaState : public StateBase {
 public:
  // 进入状态回调函数类型
  using EnterFn = std::function<void(StateContext&)>;

  // 周期更新回调函数类型
  using UpdateFn = std::function<UpdateResult(StateContext&, Duration)>;

  // 退出状态回调函数类型
  using ExitFn = std::function<void(StateContext&)>;

  // 可抢占性检查回调函数类型
  using PreemptCheckFn = std::function<bool(const StateContext&)>;

  // 抢占请求响应回调函数类型
  using PreemptReqFn =
      std::function<PreemptAck(StateContext&, const std::string&)>;

  // 异步抢占清理进度回调函数类型
  using PreemptUpdateFn =
      std::function<PreemptCleanupStatus(StateContext&, Duration)>;

  // 使用状态唯一标识构造快捷状态
  explicit LambdaState(StateId id);

  // 配置进入状态回调并返回自身引用以支持链式调用
  LambdaState& onEnter(EnterFn fn);

  // 配置周期更新回调并返回自身引用以支持链式调用
  LambdaState& onUpdate(UpdateFn fn);

  // 配置退出状态回调并返回自身引用以支持链式调用
  LambdaState& onExit(ExitFn fn);

  // 配置动态抢占检查回调并返回自身引用以支持链式调用
  LambdaState& preemptable(PreemptCheckFn fn);

  // 配置固定布尔值抢占开关并返回自身引用以支持链式调用
  template <
      // 受 SFINAE 约束的纯布尔参数类型，防止函数指针或无捕获 Lambda 隐式转换
      typename BoolT>
  typename std::enable_if<
      std::is_same<typename std::decay<BoolT>::type, bool>::value,
      LambdaState&>::type
  preemptable(
      // 是否允许被其他任务抢占的固定布尔开关
      BoolT allow) {
    return preemptable(
        PreemptCheckFn([allow](const StateContext&) { return allow; }));
  }

  // 配置抢占请求响应回调并返回自身引用以支持链式调用
  LambdaState& onPreemptRequested(PreemptReqFn fn);

  // 配置异步抢占清理回调并返回自身引用以支持链式调用
  LambdaState& onPreemptUpdate(PreemptUpdateFn fn);

  // 查询当前是否允许被抢占
  bool isPreemptable(const StateContext& ctx) const override;

  // 执行进入状态回调
  void onEnter(StateContext& ctx) override;

  // 执行周期更新回调
  UpdateResult onUpdate(StateContext& ctx, Duration dt) override;

  // 执行退出状态回调
  void onExit(StateContext& ctx) override;

  // 执行抢占请求响应回调
  PreemptAck onPreemptRequested(StateContext& ctx,
                                const std::string& reason) override;

  // 执行异步抢占清理回调
  PreemptCleanupStatus onPreemptUpdate(StateContext& ctx,
                                       Duration dt) override;

 private:
  // 用户注册的进入状态回调
  EnterFn enter_cb_;

  // 用户注册的周期更新回调
  UpdateFn update_cb_;

  // 用户注册的退出状态回调
  ExitFn exit_cb_;

  // 用户注册的可抢占性判断回调
  PreemptCheckFn preempt_check_cb_;

  // 用户注册的抢占请求响应回调
  PreemptReqFn preempt_req_cb_;

  // 用户注册的异步抢占清理回调
  PreemptUpdateFn preempt_update_cb_;
};

// 为配置器习惯命名保留的快捷状态类型别名
using LambdaStateBuilder = LambdaState;

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
