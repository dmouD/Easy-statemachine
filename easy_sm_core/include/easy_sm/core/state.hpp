#pragma once

#include <string>
#include <utility>

#include "easy_sm/core/state_context.hpp"
#include "easy_sm/core/types.hpp"

namespace easy_sm {
namespace core {

// 状态抽象接口，定义所有原子状态与复合状态需实现的生命周期与抢占协议
class IState {
 public:
  // 虚析构函数
  virtual ~IState() = default;

  // 获取状态唯一标识
  virtual const StateId& id() const noexcept = 0;

  // 查询当前状态是否为包含子状态的复合状态
  virtual bool isComposite() const noexcept = 0;

  // 查询在非 ForceImmediate 策略下当前是否允许被其他任务抢占
  virtual bool isPreemptable(const StateContext& ctx) const = 0;

  // 进入状态时触发的初始化生命周期回调
  virtual void onEnter(StateContext& ctx) = 0;

  // 状态周期性更新回调，返回值可触发自动流转
  virtual UpdateResult onUpdate(StateContext& ctx, Duration dt) = 0;

  // 退出状态时触发的清理生命周期回调
  virtual void onExit(StateContext& ctx) = 0;

  // 收到协作式抢占请求时的响应钩子，返回立即退出或进入异步清理阶段
  virtual PreemptAck onPreemptRequested(StateContext& ctx,
                                        const std::string& reason) = 0;

  // 异步抢占清理阶段每次 tick 推进的清理状态检查回调
  virtual PreemptCleanupStatus onPreemptUpdate(StateContext& ctx,
                                               Duration dt) = 0;
};

// 推荐用户继承的状态便捷基类，为所有生命周期与抢占钩子提供合理默认实现
class StateBase : public IState {
 public:
  // 使用状态唯一标识构造状态基类
  explicit StateBase(StateId id) : id_(std::move(id)) {}

  // 默认虚析构函数
  ~StateBase() override = default;

  // 获取状态唯一标识
  const StateId& id() const noexcept override { return id_; }

  // 默认返回非复合状态
  bool isComposite() const noexcept override { return false; }

  // 默认允许被其他任务抢占
  bool isPreemptable(const StateContext&) const override { return true; }

  // 默认空操作进入回调
  void onEnter(StateContext&) override {}

  // 默认返回无需周期推进状态
  UpdateResult onUpdate(StateContext&, Duration) override {
    return UpdateResult::Idle;
  }

  // 默认空操作退出回调
  void onExit(StateContext&) override {}

  // 默认响应为立即允许退出
  PreemptAck onPreemptRequested(StateContext&, const std::string&) override {
    return PreemptAck::Immediate;
  }

  // 默认响应为清理已完成
  PreemptCleanupStatus onPreemptUpdate(StateContext&, Duration) override {
    return PreemptCleanupStatus::CleanedUp;
  }

 private:
  // 状态唯一标识名称
  StateId id_;
};

// 层次化复合状态基类，支持指定默认初始子状态与历史恢复模式
class CompositeState : public StateBase {
 public:
  // 构造复合状态并配置初始子状态与历史恢复策略
  CompositeState(StateId id,
                 StateId initial_child,
                 HistoryMode history_mode = HistoryMode::None)  // 复合状态历史恢复策略
      : StateBase(std::move(id)),
        initial_child_(std::move(initial_child)),
        history_mode_(history_mode) {}

  // 默认虚析构函数
  ~CompositeState() override = default;

  // 标识当前节点为复合状态
  bool isComposite() const noexcept override { return true; }

  // 获取进入本复合状态时的默认初始子状态标识
  const StateId& initialChild() const noexcept { return initial_child_; }

  // 获取本复合状态的历史恢复模式
  HistoryMode historyMode() const noexcept { return history_mode_; }

 private:
  // 默认进入的子状态标识
  StateId initial_child_;

  // 复合状态离开后再次进入时的历史恢复策略
  HistoryMode history_mode_;
};

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
