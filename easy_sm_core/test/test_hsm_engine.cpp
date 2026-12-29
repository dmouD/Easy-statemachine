#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/cancel_token.hpp"
#include "easy_sm/core/clock.hpp"
#include "easy_sm/core/event.hpp"
#include "easy_sm/core/hooks.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/state.hpp"
#include "easy_sm/core/state_context.hpp"
#include "easy_sm/core/state_machine.hpp"
#include "easy_sm/core/transition.hpp"
#include "easy_sm/core/types.hpp"

namespace easy_sm {
namespace core {
namespace {

// 用于记录普通状态生命周期回调与上下文快照的测试状态类
class LifecycleRecorderState : public StateBase {
 public:
  // 使用状态标识与共享追踪日志构造测试状态
  LifecycleRecorderState(const StateId& id,
                         std::vector<std::string>* trace_log,
                         UpdateResult update_result = UpdateResult::Idle)
      : StateBase(id), trace_log_(trace_log), update_result_(update_result) {}

  // 进入状态时记录进入轨迹并捕获上下文信息
  void onEnter(StateContext& ctx) override {
    if (trace_log_ != nullptr) {
      trace_log_->push_back("enter:" + id());
    }
    last_epoch = ctx.epoch();
    last_cancel_token = ctx.cancelToken();
    last_active_path = ctx.activeStatePath();
    has_trigger_event = (ctx.triggerEvent() != nullptr);
    last_trigger_event_id =
        has_trigger_event ? ctx.triggerEvent()->id : EventId();
    has_temp_key_on_enter = ctx.localBlackboard().has("temp_key");
    if (write_temp_key_on_enter) {
      ctx.localBlackboard().set<int>("temp_key", 123);
    }
  }

  // 周期更新时记录轨迹并返回预设更新结果
  UpdateResult onUpdate(StateContext&, Duration) override {
    if (trace_log_ != nullptr) {
      trace_log_->push_back("update:" + id());
    }
    return update_result_;
  }

  // 退出状态时记录退出轨迹
  void onExit(StateContext&) override {
    if (trace_log_ != nullptr) {
      trace_log_->push_back("exit:" + id());
    }
  }

  // 最近一次进入该状态时分配的执行世代号
  ExecutionEpoch last_epoch{0};

  // 最近一次进入该状态时持有的取消令牌
  CancelToken last_cancel_token;

  // 最近一次进入时上下文中的活跃路径快照
  std::vector<StateId> last_active_path;

  // 最近一次进入时是否存在非空触发事件
  bool has_trigger_event{false};

  // 最近一次进入时的触发事件标识
  EventId last_trigger_event_id;

  // 进入前局部黑板中是否已存在临时键
  bool has_temp_key_on_enter{false};

  // 是否在进入状态时向局部黑板写入临时测试键
  bool write_temp_key_on_enter{false};

 private:
  // 指向外部共享生命周期轨迹数组的指针
  std::vector<std::string>* trace_log_{nullptr};

  // 每次调用 onUpdate 时返回的预设状态结果
  UpdateResult update_result_{UpdateResult::Idle};
};

// 用于记录复合状态进出顺序的测试复合状态类
class TracingCompositeState : public CompositeState {
 public:
  // 使用标识、初始子状态、历史模式与轨迹数组构造复合状态
  TracingCompositeState(const StateId& id,
                        const StateId& initial_child,
                        HistoryMode history_mode,
                        std::vector<std::string>* trace_log)
      : CompositeState(id, initial_child, history_mode),
        trace_log_(trace_log) {}

  // 进入复合状态时追加轨迹记录并捕获触发事件、执行世代与取消令牌信息
  void onEnter(StateContext& ctx) override {
    if (trace_log_ != nullptr) {
      trace_log_->push_back("enter:" + id());
    }
    last_epoch = ctx.epoch();
    last_cancel_token = ctx.cancelToken();
    has_trigger_event = (ctx.triggerEvent() != nullptr);
  }

  // 退出复合状态时追加轨迹记录
  void onExit(StateContext&) override {
    if (trace_log_ != nullptr) {
      trace_log_->push_back("exit:" + id());
    }
  }

  // 由用例控制父状态每轮上报的结果
  UpdateResult onUpdate(StateContext&, Duration) override {
    return update_result;
  }

  // 默认不触发父状态的自动流转
  UpdateResult update_result{UpdateResult::Idle};

  // 最近一次进入该复合状态时分配的执行世代号
  ExecutionEpoch last_epoch{0};

  // 最近一次进入该复合状态时持有的取消令牌
  CancelToken last_cancel_token;

  // 最近一次进入时是否存在触发事件
  bool has_trigger_event{false};

 private:
  // 指向外部共享轨迹数组的指针
  std::vector<std::string>* trace_log_{nullptr};
};

// 验证状态机启停、重置守卫条件以及初始路径与状态查询接口
TEST(HsmEngineTest, LifecycleStartStopResetAndGuards) {
  // 记录生命周期调用顺序的共享轨迹日志
  std::vector<std::string> trace_log;
  // 顶层复合状态 op
  std::shared_ptr<TracingCompositeState> op_state =
      std::make_shared<TracingCompositeState>("op", "op/move",
                                              HistoryMode::None, &trace_log);
  // 子状态 op/move
  std::shared_ptr<LifecycleRecorderState> move_state =
      std::make_shared<LifecycleRecorderState>("op/move", &trace_log);
  // 备用顶层状态 b
  std::shared_ptr<LifecycleRecorderState> b_state =
      std::make_shared<LifecycleRecorderState>("b", &trace_log);

  // 流式装配测试状态机
  StateMachineBuilder builder;
  builder.addState(op_state)
      .addState(move_state, "op")
      .addState(b_state)
      .setInitialState("op");

  // 构建状态机引擎实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);

  // 启动前所有运行态操作均应返回 NotStarted
  EXPECT_FALSE(sm->isRunning());
  EXPECT_EQ(sm->tick(), ErrorCode::NotStarted);
  EXPECT_EQ(sm->postEvent("ev"), ErrorCode::NotStarted);
  EXPECT_EQ(sm->switchTask("b"), ErrorCode::NotStarted);
  EXPECT_TRUE(sm->currentLeafState().empty());
  EXPECT_TRUE(sm->activeStatePath().empty());

  // 启动状态机并验证重复启动返回 AlreadyStarted
  EXPECT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_TRUE(sm->isRunning());
  EXPECT_EQ(sm->start(), ErrorCode::AlreadyStarted);
  EXPECT_FALSE(op_state->has_trigger_event);
  EXPECT_FALSE(move_state->has_trigger_event);

  // 验证初始活跃路径与叶子状态
  const std::vector<StateId> expected_path{"root", "op", "op/move"};
  EXPECT_EQ(sm->activeStatePath(), expected_path);
  EXPECT_EQ(sm->currentLeafState(), "op/move");
  EXPECT_EQ(sm->currentState(), "op/move");

  // 验证已注册状态集合包含所有非根状态
  const std::vector<StateId> reg_states = sm->registeredStates();
  EXPECT_EQ(reg_states.size(), static_cast<std::size_t>(3));

  // 停止状态机应按自底向上顺序退出活跃栈
  trace_log.clear();
  EXPECT_EQ(sm->stop(), ErrorCode::Ok);
  EXPECT_FALSE(sm->isRunning());
  EXPECT_EQ(sm->stop(), ErrorCode::NotStarted);
  const std::vector<std::string> expected_exit{"exit:op/move", "exit:op"};
  EXPECT_EQ(trace_log, expected_exit);
  EXPECT_TRUE(sm->activeStatePath().empty());

  // 重置状态机后应能重新正常启动
  EXPECT_EQ(sm->reset(), ErrorCode::Ok);
  trace_log.clear();
  EXPECT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_TRUE(sm->isRunning());
  const std::vector<std::string> expected_reenter{"enter:op", "enter:op/move"};
  EXPECT_EQ(trace_log, expected_reenter);
}

// 验证三层嵌套 HSM 的 LCP 最小公共祖先计算与 External/Internal/Local 转移语义
TEST(HsmEngineTest, MultiLevelLcaAndTransitionKinds) {
  // 记录所有状态进出与转移动作的轨迹日志
  std::vector<std::string> trace_log;
  // 顶层复合状态 op
  std::shared_ptr<TracingCompositeState> op =
      std::make_shared<TracingCompositeState>("op", "op/nav", HistoryMode::None,
                                              &trace_log);
  // 二级复合状态 op/nav
  std::shared_ptr<TracingCompositeState> op_nav =
      std::make_shared<TracingCompositeState>("op/nav", "op/nav/cruise",
                                              HistoryMode::None, &trace_log);
  // 三级巡航叶子状态
  std::shared_ptr<LifecycleRecorderState> cruise =
      std::make_shared<LifecycleRecorderState>("op/nav/cruise", &trace_log);
  // 三级避障叶子状态
  std::shared_ptr<LifecycleRecorderState> avoid =
      std::make_shared<LifecycleRecorderState>("op/nav/avoid", &trace_log);
  // 二级充电叶子状态（开启进入时写入局部黑板临时键）
  std::shared_ptr<LifecycleRecorderState> charge =
      std::make_shared<LifecycleRecorderState>("op/charge", &trace_log);
  charge->write_temp_key_on_enter = true;
  // 顶层空闲状态
  std::shared_ptr<LifecycleRecorderState> idle =
      std::make_shared<LifecycleRecorderState>("idle", &trace_log);

  // 创建用于记录转移动作的辅助回调函数
  auto make_action = [&trace_log](const std::string& tag) {
    return [&trace_log, tag](StateContext&, const Event&) {
      trace_log.push_back("action:" + tag);
    };
  };

  // 记录内部转移动作执行时是否仍能读到临时键
  bool internal_action_saw_temp_key = false;

  // 装配三层层次状态机并配置多种语义转移规则
  StateMachineBuilder builder;
  builder.addState(op)
      .addState(op_nav, "op")
      .addState(cruise, "op/nav")
      .addState(avoid, "op/nav")
      .addState(charge, "op")
      .addState(idle)
      .setInitialState("op")
      .addTransition("op/nav/cruise", "ev.dock", "op/charge", nullptr,
                     make_action("ev.dock"))
      .addTransition(TransitionRule("op/charge", "ev.retry", "op/charge",
                                    TransitionKind::External, nullptr,
                                    make_action("ev.retry")))
      .addTransition(TransitionRule(
          "op/charge", "ev.refresh", "", TransitionKind::Internal, nullptr,
          [&trace_log, &internal_action_saw_temp_key](StateContext& ctx,
                                                      const Event&) {
            trace_log.push_back("action:ev.refresh");
            internal_action_saw_temp_key = ctx.localBlackboard().has("temp_key");
          }))
      .addTransition(TransitionRule("op", "ev.avoid", "op/nav/avoid",
                                    TransitionKind::Local, nullptr,
                                    make_action("ev.avoid")));

  // 构建并启动状态机
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "op/nav/cruise");

  // 1. 跨子树转移 op/nav/cruise -> op/charge：op 不应退出与重进
  trace_log.clear();
  ASSERT_EQ(sm->postEvent("ev.dock"), ErrorCode::Ok);
  sm->processEvents();
  const std::vector<std::string> dock_trace{
      "exit:op/nav/cruise", "exit:op/nav", "action:ev.dock", "enter:op/charge"};
  EXPECT_EQ(trace_log, dock_trace);
  EXPECT_EQ(sm->currentLeafState(), "op/charge");

  // 2. Internal 内部转移：不触发 onExit/onEnter，世代与局部黑板保持不变
  const ExecutionEpoch epoch_before_internal = charge->last_epoch;
  const CancelToken token_before_internal = charge->last_cancel_token;
  trace_log.clear();
  ASSERT_EQ(sm->postEvent("ev.refresh"), ErrorCode::Ok);
  sm->processEvents();
  const std::vector<std::string> internal_trace{"action:ev.refresh"};
  EXPECT_EQ(trace_log, internal_trace);
  EXPECT_EQ(charge->last_epoch, epoch_before_internal);
  EXPECT_FALSE(token_before_internal.isCancelled());
  EXPECT_TRUE(internal_action_saw_temp_key);

  // 3. External 自转移：先退出再重进，旧令牌取消、世代递增且局部黑板重建
  trace_log.clear();
  ASSERT_EQ(sm->postEvent("ev.retry"), ErrorCode::Ok);
  sm->processEvents();
  const std::vector<std::string> retry_trace{"exit:op/charge", "action:ev.retry",
                                             "enter:op/charge"};
  EXPECT_EQ(trace_log, retry_trace);
  EXPECT_TRUE(token_before_internal.isCancelled());
  EXPECT_GT(charge->last_epoch, epoch_before_internal);
  EXPECT_FALSE(charge->has_temp_key_on_enter);

  // 4. Local 局部转移 op -> op/nav/avoid：源复合状态 op 保持激活不退出
  trace_log.clear();
  ASSERT_EQ(sm->postEvent("ev.avoid"), ErrorCode::Ok);
  sm->processEvents();
  const std::vector<std::string> local_trace{
      "exit:op/charge", "action:ev.avoid", "enter:op/nav",
      "enter:op/nav/avoid"};
  EXPECT_EQ(trace_log, local_trace);
  EXPECT_EQ(sm->currentLeafState(), "op/nav/avoid");
}

// 验证事件自底向上冒泡、全局通配规则抢占、守卫优先级仲裁与可用事件查询
TEST(HsmEngineTest, EventBubblingWildcardAndPriorityTieBreak) {
  // 记录关键动作轨迹的数组
  std::vector<std::string> trace_log;
  // 控制高优先级守卫是否放行的开关变量
  bool allow_high_branch = true;

  // 构建包含父子冲突事件、全局急停与多优先级分支的状态机
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<TracingCompositeState>(
          "op", "op/nav", HistoryMode::None, &trace_log))
      .addState(std::make_shared<TracingCompositeState>(
                    "op/nav", "op/nav/cruise", HistoryMode::None, &trace_log),
                "op")
      .addState(std::make_shared<LifecycleRecorderState>("op/nav/cruise",
                                                         &trace_log),
                "op/nav")
      .addState(
          std::make_shared<LifecycleRecorderState>("op/nav/avoid", &trace_log),
          "op/nav")
      .addState(std::make_shared<LifecycleRecorderState>("idle", &trace_log))
      .addState(
          std::make_shared<LifecycleRecorderState>("branch_low", &trace_log))
      .addState(
          std::make_shared<LifecycleRecorderState>("branch_high", &trace_log))
      .addState(std::make_shared<LifecycleRecorderState>("estop", &trace_log))
      .setInitialState("op")
      .addTransition("op/nav/cruise", "ev.pause", "op/nav/avoid")
      .addTransition("op", "ev.pause", "idle")
      .addTransition("op", "ev.abort_op", "idle")
      .addTransition(TransitionRule(
          "idle", "ev.select", "branch_low", TransitionKind::External,
          [](const StateContext&, const Event&) { return true; }, nullptr, 5))
      .addTransition(TransitionRule(
          "idle", "ev.select", "branch_high", TransitionKind::External,
          [&allow_high_branch](const StateContext&, const Event&) {
            return allow_high_branch;
          },
          nullptr, 20))
      .addGlobalTransition("ev.estop", "estop");

  // 构建并启动状态机
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 验证 availableEvents 返回活跃链规则与全局规则的去重并集
  const std::vector<EventId> events = sm->availableEvents();
  EXPECT_NE(std::find(events.begin(), events.end(), "ev.pause"), events.end());
  EXPECT_NE(std::find(events.begin(), events.end(), "ev.abort_op"),
            events.end());
  EXPECT_NE(std::find(events.begin(), events.end(), "ev.estop"), events.end());
  EXPECT_EQ(std::count(events.begin(), events.end(), "ev.pause"), 1);

  // 子状态优先拦截相同事件 ev.pause
  ASSERT_EQ(sm->postEvent("ev.pause"), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "op/nav/avoid");

  // 子状态未处理 ev.abort_op 时应冒泡至父状态 op 并退出整个 op 子树
  trace_log.clear();
  ASSERT_EQ(sm->postEvent("ev.abort_op"), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "idle");
  const std::vector<std::string> abort_trace{
      "exit:op/nav/avoid", "exit:op/nav", "exit:op", "enter:idle"};
  EXPECT_EQ(trace_log, abort_trace);

  // 同源同事件优先级仲裁：priority=20 优先于 priority=5
  ASSERT_EQ(sm->postEvent("ev.select"), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "branch_high");

  // 验证全局通配规则在 Critical 优先级下可从任意状态直接切入 estop
  ASSERT_EQ(sm->postEvent("ev.estop", EventPriority::Critical), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "estop");

  // 重置并重新进入 idle，高优先级守卫为 false 时应回落到低优先级规则
  ASSERT_EQ(sm->reset(), ErrorCode::Ok);
  allow_high_branch = false;
  // 通过 switchTask 测试守卫回落：先构造仅以 idle 为初态的新机或直接使用全局转移回到 idle
  StateMachineBuilder builder2;
  builder2.addState(std::make_shared<LifecycleRecorderState>("idle", &trace_log))
      .addState(
          std::make_shared<LifecycleRecorderState>("branch_low", &trace_log))
      .addState(
          std::make_shared<LifecycleRecorderState>("branch_high", &trace_log))
      .setInitialState("idle")
      .addTransition(TransitionRule(
          "idle", "ev.select", "branch_low", TransitionKind::External,
          [](const StateContext&, const Event&) { return true; }, nullptr, 5))
      .addTransition(TransitionRule(
          "idle", "ev.select", "branch_high", TransitionKind::External,
          [&allow_high_branch](const StateContext&, const Event&) {
            return allow_high_branch;
          },
          nullptr, 20));
  std::unique_ptr<StateMachine> sm2 = builder2.build();
  ASSERT_NE(sm2, nullptr);
  ASSERT_EQ(sm2->start(), ErrorCode::Ok);
  ASSERT_EQ(sm2->postEvent("ev.select"), ErrorCode::Ok);
  sm2->processEvents();
  EXPECT_EQ(sm2->currentLeafState(), "branch_low");
}

// 同名规则之间夹有无关事件时，守卫逐级回退且内部动作保留完整快照
TEST(HsmEngineTest, SparseGuardFallbackRetainsContextSnapshots) {
  // 按调用顺序保存守卫与内部动作的上下文，待退出整个子树后再检查
  std::vector<StateContext> snapshots;
  // 拒绝当前候选，继续匹配同名规则或上层规则
  const auto reject = [&](const StateContext& ctx, const Event&) {
    snapshots.push_back(ctx);
    return false;
  };
  // 父状态最终匹配的内部动作
  const auto record = [&](StateContext& ctx, const Event&) {
    snapshots.push_back(ctx);
  };

  // 将无关规则穿插在两条同源同事件规则之间
  StateMachineBuilder builder;
  builder.addCompositeState("patrol", "patrol/move")
      .addLambdaState("patrol/move", nullptr, "patrol")
      .addLambdaState("idle", nullptr)
      .setInitialState("patrol")
      .addGlobalTransition("route", "idle", reject)
      .addTransition("patrol/move", "route", "idle", reject)
      .addTransition("patrol", "route", "idle", reject)
      .addTransition("patrol", "leave", "idle")
      .addTransition(TransitionRule("patrol", "route", "",
                                    TransitionKind::Internal, nullptr, record));
  // 先消费无匹配事件，再命中内部动作，最后退出巡检
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("unknown"), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("route"), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("leave"), ErrorCode::Ok);
  EXPECT_EQ(sm->processEvents(), 3u);
  EXPECT_EQ(sm->currentState(), "idle");

  ASSERT_EQ(snapshots.size(), 4u);
  EXPECT_EQ(snapshots[0].stateId(), "patrol/move");
  EXPECT_EQ(snapshots[1].stateId(), "patrol/move");
  EXPECT_EQ(snapshots[2].stateId(), "patrol");
  EXPECT_EQ(snapshots[3].stateId(), "patrol");
  EXPECT_EQ(snapshots[0].epoch(), snapshots[1].epoch());
  EXPECT_NE(snapshots[1].epoch(), snapshots[2].epoch());
  EXPECT_EQ(snapshots[2].epoch(), snapshots[3].epoch());
  // 每个快照应保留匹配时的完整路径和原始事件
  const std::vector<StateId> expected_path{"root", "patrol", "patrol/move"};
  for (const auto& snapshot : snapshots) {
    EXPECT_EQ(snapshot.activeStatePath(), expected_path);
    ASSERT_NE(snapshot.triggerEvent(), nullptr);
    EXPECT_EQ(snapshot.triggerEvent()->id, "route");
    EXPECT_TRUE(snapshot.cancelToken().isCancelled());
  }
}

// 验证复合状态的 None、Shallow、Deep 历史恢复模式以及 reset 清空历史
TEST(HsmEngineTest, HistoryModesNoneShallowDeep) {
  // 记录进入路径验证所需的空轨迹日志
  std::vector<std::string> trace_log;
  // 装配分别采用 None、Shallow 与 Deep 的三组复合子树
  StateMachineBuilder builder;
  builder.addState(std::make_shared<LifecycleRecorderState>("idle", &trace_log))
      // 1. None 模式复合状态
      .addCompositeState("m_none", "m_none/s1", HistoryMode::None)
      .addState(
          std::make_shared<LifecycleRecorderState>("m_none/s1", &trace_log),
          "m_none")
      .addState(
          std::make_shared<LifecycleRecorderState>("m_none/s2", &trace_log),
          "m_none")
      // 2. Shallow 模式复合状态（其子状态为普通复合状态）
      .addCompositeState("m_shallow", "m_shallow/g1", HistoryMode::Shallow)
      .addCompositeState("m_shallow/g1", "m_shallow/g1/step1",
                         HistoryMode::None, "m_shallow")
      .addState(std::make_shared<LifecycleRecorderState>("m_shallow/g1/step1",
                                                         &trace_log),
                "m_shallow/g1")
      .addState(std::make_shared<LifecycleRecorderState>("m_shallow/g1/step2",
                                                         &trace_log),
                "m_shallow/g1")
      .addCompositeState("m_shallow/g2", "m_shallow/g2/step1",
                         HistoryMode::None, "m_shallow")
      .addState(std::make_shared<LifecycleRecorderState>("m_shallow/g2/step1",
                                                         &trace_log),
                "m_shallow/g2")
      .addState(std::make_shared<LifecycleRecorderState>("m_shallow/g2/step2",
                                                         &trace_log),
                "m_shallow/g2")
      // 3. Deep 模式复合状态
      .addCompositeState("m_deep", "m_deep/g1", HistoryMode::Deep)
      .addCompositeState("m_deep/g1", "m_deep/g1/step1", HistoryMode::None,
                         "m_deep")
      .addState(std::make_shared<LifecycleRecorderState>("m_deep/g1/step1",
                                                         &trace_log),
                "m_deep/g1")
      .addState(std::make_shared<LifecycleRecorderState>("m_deep/g1/step2",
                                                         &trace_log),
                "m_deep/g1")
      .addCompositeState("m_deep/g2", "m_deep/g2/step1", HistoryMode::None,
                         "m_deep")
      .addState(std::make_shared<LifecycleRecorderState>("m_deep/g2/step1",
                                                         &trace_log),
                "m_deep/g2")
      .addState(std::make_shared<LifecycleRecorderState>("m_deep/g2/step2",
                                                         &trace_log),
                "m_deep/g2")
      .setInitialState("idle")
      .addTransition("idle", "ev.go_none", "m_none")
      .addTransition("m_none/s1", "ev.next", "m_none/s2")
      .addTransition("m_none", "ev.leave", "idle")
      .addTransition("idle", "ev.go_shallow", "m_shallow")
      .addTransition("m_shallow/g1/step1", "ev.to_g2", "m_shallow/g2/step1")
      .addTransition("m_shallow/g2/step1", "ev.step2", "m_shallow/g2/step2")
      .addTransition("m_shallow", "ev.leave", "idle")
      .addTransition("idle", "ev.go_deep", "m_deep")
      .addTransition("m_deep/g1/step1", "ev.to_g2", "m_deep/g2/step1")
      .addTransition("m_deep/g2/step1", "ev.step2", "m_deep/g2/step2")
      .addTransition("m_deep", "ev.leave", "idle");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 验证 HistoryMode::None 不记录历史，重入时回到 s1
  sm->postEvent("ev.go_none");
  sm->postEvent("ev.next");
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "m_none/s2");
  sm->postEvent("ev.leave");
  sm->postEvent("ev.go_none");
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "m_none/s1");
  sm->postEvent("ev.leave");
  sm->processEvents();

  // 验证 HistoryMode::Shallow 记住直接子状态 g2，并进入 g2 的初始子状态 step1
  sm->postEvent("ev.go_shallow");
  sm->postEvent("ev.to_g2");
  sm->postEvent("ev.step2");
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "m_shallow/g2/step2");
  sm->postEvent("ev.leave");
  sm->postEvent("ev.go_shallow");
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "m_shallow/g2/step1");
  sm->postEvent("ev.leave");
  sm->processEvents();

  // 验证 HistoryMode::Deep 记住完整深层叶子状态 step2
  sm->postEvent("ev.go_deep");
  sm->postEvent("ev.to_g2");
  sm->postEvent("ev.step2");
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "m_deep/g2/step2");
  sm->postEvent("ev.leave");
  sm->postEvent("ev.go_deep");
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "m_deep/g2/step2");

  // 验证 reset() 会清除所有深历史缓存
  ASSERT_EQ(sm->reset(), ErrorCode::Ok);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  sm->postEvent("ev.go_deep");
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "m_deep/g1/step1");
}

// 停止应保存最近的活跃子状态，重置才清除历史
TEST(HsmEngineTest, StopPreservesLatestHistoryUntilReset) {
  // 分别检查无历史、浅历史和深历史的重新启动行为
  for (const auto mode : {HistoryMode::None, HistoryMode::Shallow, HistoryMode::Deep}) {
    // 包含两个可切换子状态的初始复合状态
    StateMachineBuilder builder;
    builder.addCompositeState("task", "first", mode)
        .addLambdaState("first", nullptr, "task")
        .addLambdaState("second", nullptr, "task")
        .addTransition("first", "next", "second")
        .setInitialState("task");
    // 运行到非初始子状态后停止再启动
    auto sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    ASSERT_EQ(sm->postEvent("next"), ErrorCode::Ok);
    ASSERT_EQ(sm->processEvents(), 1u);
    ASSERT_EQ(sm->currentLeafState(), "second");
    ASSERT_EQ(sm->stop(), ErrorCode::Ok);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), mode == HistoryMode::None ? "first" : "second");
    ASSERT_EQ(sm->reset(), ErrorCode::Ok);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "first");
  }
}

// 父状态先到达超时时限时，不能触发还未超时的子状态规则
TEST(HsmEngineTest, ParentTimeoutSkipsChildRule) {
  // 用模拟时钟独立控制父子状态的驻留时间
  auto clock = std::make_shared<MockClock>();
  // 让引擎使用可控时钟
  StateMachineOptions opts;
  opts.clock = clock;
  // 父状态超时比子状态早，两个状态分别配置不同目标
  StateMachineBuilder builder(opts);
  builder.addCompositeState("task", "step", HistoryMode::None, builtin::kRootStateId,
                            StateConfig(std::chrono::milliseconds(10)))
      .addLambdaState("step", nullptr, "task", StateConfig(std::chrono::seconds(1)))
      .addLambdaState("task_timeout", nullptr)
      .addLambdaState("step_timeout", nullptr)
      .onTimeout("task", "task_timeout")
      .onTimeout("step", "step_timeout")
      .setInitialState("task");
  // 仅推进到父状态的超时边界
  auto sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  clock->advance(std::chrono::milliseconds(10));
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "task_timeout");
}

// 父子状态的完成事件独立入队，只有子状态自身的结果才能触发其规则
TEST(HsmEngineTest, ParentAndChildCompletionsAreIndependent) {
  // 两类内置完成事件都应从产生结果的帧向上冒泡
  for (const auto result : {UpdateResult::Succeeded, UpdateResult::Failed}) {
    // 模拟持续返回相同结果的复合状态
    auto parent = std::make_shared<TracingCompositeState>(
        "task", "step", HistoryMode::None, nullptr);
    parent->update_result = result;
    // 子状态在第二轮才报告结果
    auto child_result = UpdateResult::Idle;
    // 只让子状态响应自身成功或失败
    StateMachineBuilder builder;
    builder.addState(parent)
        .addLambdaState("step", [&](LambdaState& state) {
          // 按测试进度切换子状态的返回值
          state.onUpdate([&](StateContext&, Duration) { return child_result; });
        }, "task")
        .addLambdaState("done", nullptr)
        .addLambdaState("failed", nullptr)
        .onDone("step", "done")
        .onFail("step", "failed")
        .setInitialState("task");
    // 第一轮只有父状态完成，第二轮父子状态都完成
    auto sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    ASSERT_EQ(sm->currentLeafState(), "step");
    child_result = result;
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(),
              result == UpdateResult::Succeeded ? "done" : "failed");
  }
}

// 验证直接强切与紧急事件覆盖异步清理后，已取消的父状态必须重新进入
TEST(HsmEngineTest, OverrideReentersCancelledAncestor) {
  // 分别通过强制任务切换和紧急事件转入同级子状态
  for (const bool use_event : {false, true}) {
    // 记录父状态进入时的世代与取消令牌
    auto parent = std::make_shared<TracingCompositeState>(
        "task", "first", HistoryMode::None, nullptr);
    // 首次切出整个复合状态时让子状态等待异步清理
    StateMachineBuilder builder;
    builder.addState(parent)
        .addLambdaState("first", [](LambdaState& state) {
          // 模拟尚未完成的清理
          state.onPreemptRequested([](StateContext&, const std::string&) {
            return PreemptAck::AsyncCleanup;
          });
        }, "task")
        .addLambdaState("second", nullptr, "task")
        .addLambdaState("outside", nullptr)
        .addTransition("first", "override", "second")
        .setInitialState("task");
    // 先请求切出父状态，确保父子令牌都已取消
    auto sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    // 记录旧世代，用于验证延迟事件已失效
    const auto old_epoch = parent->last_epoch;
    // 记录待清理任务的切换回执
    auto pending = sm->switchTaskAsync("outside");
    ASSERT_EQ(sm->processEvents(), 1u);
    ASSERT_TRUE(sm->isPreempting());
    ASSERT_TRUE(parent->last_cancel_token.isCancelled());

    if (use_event) {
      ASSERT_EQ(sm->postEvent("override", EventPriority::Critical), ErrorCode::Ok);
      ASSERT_EQ(sm->processEvents(), 1u);
    } else {
      // 记录覆盖请求的切换回执
      auto forced = sm->switchTaskAsync("second", PreemptPolicy::ForceImmediate);
      ASSERT_EQ(sm->processEvents(), 1u);
      EXPECT_EQ(forced.get(), ErrorCode::Ok);
    }
    EXPECT_EQ(pending.get(), ErrorCode::PreemptRejected);
    EXPECT_EQ(sm->currentLeafState(), "second");
    EXPECT_FALSE(sm->isPreempting());
    EXPECT_NE(parent->last_epoch, old_epoch);
    EXPECT_FALSE(parent->last_cancel_token.isCancelled());
    EXPECT_FALSE(sm->postEventIfCurrent(old_epoch, "stale"));
  }
}

// 验证 UpdateResult 自动流转与基于 MockClock 的毫秒级状态超时检测
TEST(HsmEngineTest, UpdateResultAutoFlowAndMockClockTimeout) {
  // 创建从零时刻起步的模拟时钟
  std::shared_ptr<MockClock> mock_clock = std::make_shared<MockClock>();
  // 控制 step_ok 状态第一次返回 Running、第二次返回 Succeeded 的计数器
  int ok_ticks = 0;

  // 配置状态机使用模拟时钟
  StateMachineOptions opts;
  opts.clock = mock_clock;

  // 装配包含 onDone、onFail 与 onTimeout 的工作流状态机
  StateMachineBuilder builder(opts);
  builder
      .addLambdaState("step_ok",
                      [&ok_ticks](LambdaState& s) {
                        s.onUpdate([&ok_ticks](StateContext&, Duration) {
                          ++ok_ticks;
                          return (ok_ticks == 1) ? UpdateResult::Running
                                                 : UpdateResult::Succeeded;
                        });
                      })
      .addLambdaState("step_fail",
                      [](LambdaState& s) {
                        s.onUpdate([](StateContext&, Duration) {
                          return UpdateResult::Failed;
                        });
                      })
      .addLambdaState("timed_wait", [](LambdaState&) {}, builtin::kRootStateId,
                      StateConfig(std::chrono::milliseconds(500)))
      .addLambdaState("done_state", [](LambdaState&) {})
      .setInitialState("step_ok")
      .onDone("step_ok", "step_fail")
      .onFail("step_fail", "timed_wait")
      .onTimeout("timed_wait", "done_state");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "step_ok");

  // 第 1 次 tick：step_ok 返回 Running，停留在 step_ok
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "step_ok");

  // 第 2 次 tick：step_ok 返回 Succeeded 并自动流转到 step_fail
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "step_fail");

  // 第 3 次 tick：step_fail 返回 Failed 并自动流转到 timed_wait
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "timed_wait");

  // 推进 499ms：尚未超时，应停留在 timed_wait 且 timeInState 为 499ms
  mock_clock->advance(std::chrono::milliseconds(499));
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "timed_wait");
  EXPECT_EQ(sm->timeInState(), std::chrono::milliseconds(499));

  // 再推进 1ms 达到 500ms 阈值：自动触发 onTimeout 并流转到 done_state
  mock_clock->advance(std::chrono::milliseconds(1));
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "done_state");
}

// 验证局部黑板作用域链继承、遮蔽、非隔离共享与 Event::payload 传递
TEST(HsmEngineTest, ScopedLocalBlackboardAndPayloadInheritance) {
  // 记录子状态读取到的黑板与负载参数结果
  int sub1_seen_mission = -1;
  int sub2_seen_mission = -1;
  // sub2 是否意外读取到 sub1 的临时键
  bool sub2_has_ephemeral = true;
  // sub2 是否读取到全局标志
  bool sub2_seen_global_flag = false;
  // sub3 是否读取到非隔离父黑板共享键值
  int sub3_seen_shared_from_parent = -1;
  // sub2 从触发事件负载中读取的模式字段
  std::string sub2_seen_payload_mode;

  // 使用自定义父状态在 onEnter 中写入局部作用域键 mission_id=42
  class ParentScopeState : public CompositeState {
   public:
    // 构造预设局部作用域父状态
    ParentScopeState()
        : CompositeState("op_comp", "op_comp/sub1", HistoryMode::None) {}

    // 进入父状态时同时设置根黑板与父局部黑板键
    void onEnter(StateContext& ctx) override {
      ctx.blackboard().set<bool>("global_flag", true);
      ctx.localBlackboard().set<int>("mission_id", 42);
    }
  };

  StateMachineBuilder final_builder;
  final_builder.addState(std::make_shared<LambdaState>("op"))
      .addState(std::make_shared<ParentScopeState>())
      .addLambdaState("op_comp/sub1",
                      [&sub1_seen_mission](LambdaState& s) {
                        s.onEnter([&sub1_seen_mission](StateContext& ctx) {
                          sub1_seen_mission =
                              ctx.localBlackboard().getOr<int>("mission_id",
                                                               -1);
                          ctx.localBlackboard().set<int>("mission_id", 99);
                          ctx.localBlackboard().set<int>("ephemeral", 777);
                        });
                      },
                      "op_comp")
      .addLambdaState(
          "op_comp/sub2",
          [&](LambdaState& s) {
            s.onEnter([&](StateContext& ctx) {
              sub2_seen_mission =
                  ctx.localBlackboard().getOr<int>("mission_id", -1);
              sub2_has_ephemeral = ctx.localBlackboard().has("ephemeral");
              sub2_seen_global_flag =
                  ctx.blackboard().getOr<bool>("global_flag", false);
              if (ctx.triggerEvent() != nullptr &&
                  ctx.triggerEvent()->payload) {
                ctx.triggerEvent()->payload->tryGet<std::string>(
                    "mode", sub2_seen_payload_mode);
              }
            });
          },
          "op_comp")
      .addLambdaState("op_comp/sub3",
                      [](LambdaState& s) {
                        s.onEnter([](StateContext& ctx) {
                          ctx.localBlackboard().set<int>("shared_key", 888);
                        });
                      },
                      "op_comp",
                      StateConfig(Duration::zero(), std::chrono::seconds(5),
                                  false))
      .addLambdaState("op_comp/sub4",
                      [&sub3_seen_shared_from_parent](LambdaState& s) {
                        s.onEnter([&sub3_seen_shared_from_parent](
                                      StateContext& ctx) {
                          sub3_seen_shared_from_parent =
                              ctx.localBlackboard().getOr<int>("shared_key",
                                                               -1);
                        });
                      },
                      "op_comp")
      .setInitialState("op")
      .addTransition("op", "ev.enter_comp", "op_comp")
      .addTransition("op_comp/sub1", "ev.to_sub2", "op_comp/sub2")
      .addTransition("op_comp/sub2", "ev.to_sub3", "op_comp/sub3")
      .addTransition("op_comp/sub3", "ev.to_sub4", "op_comp/sub4");

  std::unique_ptr<StateMachine> sm = final_builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 进入复合状态 op_comp -> op_comp/sub1
  ASSERT_EQ(sm->postEvent("ev.enter_comp"), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sub1_seen_mission, 42);

  // 携带负载黑板触发 sub1 -> sub2：父作用域仍为 42 且 sub1 的临时键已销毁
  std::shared_ptr<Blackboard> payload_bb = Blackboard::createRoot();
  payload_bb->set<std::string>("mode", "fast");
  ASSERT_EQ(sm->postEvent(Event::make("ev.to_sub2", EventPriority::Normal,
                                      "test", payload_bb)),
            ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sub2_seen_mission, 42);
  EXPECT_FALSE(sub2_has_ephemeral);
  EXPECT_TRUE(sub2_seen_global_flag);
  EXPECT_EQ(sub2_seen_payload_mode, "fast");

  // 验证 isolate_local_blackboard=false 时写入直接作用于父作用域并被兄弟状态可见
  ASSERT_EQ(sm->postEvent("ev.to_sub3"), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.to_sub4"), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sub3_seen_shared_from_parent, 888);
}

// 验证状态回调与观测器中重入调用 stop 与 reset 不会导致崩溃、无限递归或状态栈损坏
TEST(HsmEngineTest, ReentrantStopAndResetInLifecycleAndObserver) {
  // 1. 转移 a -> b 期间 a 的 onExit 重入调用 stop()：不得崩溃且不能进入 b
  {
    // 指向状态机实例的裸指针，供状态回调重入调用
    StateMachine* raw_sm = nullptr;
    // 记录状态 a 退出回调执行次数
    int a_exit_count = 0;
    // 记录状态 b 进入回调执行次数
    int b_enter_count = 0;
    // 记录重入调用 stop() 的返回码
    ErrorCode stop_rc = ErrorCode::InternalError;

    // 构造用于验证退出时重入停止的流式装配器
    StateMachineBuilder builder;
    builder
        .addLambdaState("a",
                        [&](LambdaState& s) {
                          s.onExit([&](StateContext&) {
                            ++a_exit_count;
                            if (raw_sm != nullptr) {
                              stop_rc = raw_sm->stop();
                            }
                          });
                        })
        .addLambdaState("b",
                        [&](LambdaState& s) {
                          s.onEnter([&](StateContext&) { ++b_enter_count; });
                        })
        .setInitialState("a")
        .addTransition("a", "ev.go", "b");

    // 构建并启动状态机实例
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    raw_sm = sm.get();
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    ASSERT_EQ(sm->postEvent("ev.go"), ErrorCode::Ok);
    sm->processEvents();

    EXPECT_EQ(stop_rc, ErrorCode::Ok);
    EXPECT_EQ(a_exit_count, 1);
    EXPECT_EQ(b_enter_count, 0);
    EXPECT_FALSE(sm->isRunning());
    EXPECT_TRUE(sm->activeStatePath().empty());
    EXPECT_TRUE(sm->currentLeafState().empty());
    EXPECT_EQ(sm->stop(), ErrorCode::NotStarted);
  }

  // 2. stop() 退出栈期间 onExit 重入调用 reset()：不得无限递归并应清空历史缓存
  {
    // 指向状态机实例的裸指针，供退出回调重入调用
    StateMachine* raw_sm = nullptr;
    // 记录状态 a 退出回调执行次数
    int a_exit_count = 0;
    // 记录重入调用 reset() 的返回码
    ErrorCode reset_rc = ErrorCode::InternalError;

    // 构造含深历史复合状态与退出重入重置状态的状态机装配器
    StateMachineBuilder builder;
    builder.addCompositeState("comp", "comp/s1", HistoryMode::Deep)
        .addLambdaState("comp/s1", [](LambdaState&) {}, "comp")
        .addLambdaState("comp/s2", [](LambdaState&) {}, "comp")
        .addLambdaState("a",
                        [&](LambdaState& s) {
                          s.onExit([&](StateContext&) {
                            ++a_exit_count;
                            if (raw_sm != nullptr) {
                              reset_rc = raw_sm->reset();
                            }
                          });
                        })
        .setInitialState("comp")
        .addTransition("comp/s1", "ev.s2", "comp/s2")
        .addTransition("comp/s2", "ev.to_a", "a");

    // 构建并启动状态机实例
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    raw_sm = sm.get();
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    // 先切换到 comp/s2 再离开 comp 进入 a，使 comp 缓存深历史 comp/s2
    ASSERT_EQ(sm->postEvent("ev.s2"), ErrorCode::Ok);
    ASSERT_EQ(sm->postEvent("ev.to_a"), ErrorCode::Ok);
    sm->processEvents();
    ASSERT_EQ(sm->currentLeafState(), "a");

    // stop() 期间 a::onExit 重入 reset() 应安全完成且清空历史
    EXPECT_EQ(sm->stop(), ErrorCode::Ok);
    EXPECT_EQ(reset_rc, ErrorCode::Ok);
    EXPECT_EQ(a_exit_count, 1);
    EXPECT_FALSE(sm->isRunning());
    EXPECT_TRUE(sm->activeStatePath().empty());
    EXPECT_EQ(sm->stop(), ErrorCode::NotStarted);

    // 重新启动后应进入默认子状态 comp/s1，而非先前缓存的 comp/s2
    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "comp/s1");
  }

  // 3. CompositeState::onEnter 内重入调用 stop()：不得继续进入子状态且栈应清空
  {
    // 指向状态机实例的裸指针，供复合状态进入回调重入调用
    StateMachine* raw_sm = nullptr;
    // 记录父复合状态进入次数
    int comp_enter_count = 0;
    // 记录父复合状态退出次数
    int comp_exit_count = 0;
    // 记录子状态进入次数
    int child_enter_count = 0;
    // 捕获父复合状态进入时持有的取消令牌
    CancelToken comp_token;
    // 记录重入调用 stop() 的返回码
    ErrorCode stop_rc = ErrorCode::InternalError;

    // 在进入回调中重入停止状态机的测试复合状态类
    class StopOnEnterComposite : public CompositeState {
     public:
      // 构造带计数与状态机指针引用的测试复合状态
      StopOnEnterComposite(StateMachine** sm_ptr,
                           int* enter_cnt,
                           int* exit_cnt,
                           CancelToken* token_out,
                           ErrorCode* rc_out)
          : CompositeState("comp", "comp/child", HistoryMode::None),
            sm_ptr_(sm_ptr),
            enter_cnt_(enter_cnt),
            exit_cnt_(exit_cnt),
            token_out_(token_out),
            rc_out_(rc_out) {}

      // 进入复合状态时立即调用 stop()
      void onEnter(StateContext& ctx) override {
        ++(*enter_cnt_);
        *token_out_ = ctx.cancelToken();
        if (*sm_ptr_ != nullptr) {
          *rc_out_ = (*sm_ptr_)->stop();
        }
      }

      // 退出复合状态时递增退出计数
      void onExit(StateContext&) override { ++(*exit_cnt_); }

     private:
      // 状态机裸指针地址
      StateMachine** sm_ptr_{nullptr};
      // 进入次数计数器指针
      int* enter_cnt_{nullptr};
      // 退出次数计数器指针
      int* exit_cnt_{nullptr};
      // 输出取消令牌指针
      CancelToken* token_out_{nullptr};
      // 输出停止返回码指针
      ErrorCode* rc_out_{nullptr};
    };

    // 装配父状态进入即停止的状态机
    StateMachineBuilder builder;
    builder
        .addState(std::make_shared<StopOnEnterComposite>(
            &raw_sm, &comp_enter_count, &comp_exit_count, &comp_token,
            &stop_rc))
        .addLambdaState(
            "comp/child",
            [&](LambdaState& s) {
              s.onEnter([&](StateContext&) { ++child_enter_count; });
            },
            "comp")
        .setInitialState("comp");

    // 构建状态机并验证启动过程中触发 stop() 后不会进入子状态
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    raw_sm = sm.get();
    EXPECT_EQ(sm->start(), ErrorCode::Ok);

    EXPECT_EQ(stop_rc, ErrorCode::Ok);
    EXPECT_EQ(comp_enter_count, 1);
    EXPECT_EQ(comp_exit_count, 1);
    EXPECT_EQ(child_enter_count, 0);
    EXPECT_TRUE(comp_token.isCancelled());
    EXPECT_FALSE(sm->isRunning());
    EXPECT_TRUE(sm->activeStatePath().empty());
    EXPECT_TRUE(sm->currentLeafState().empty());
  }

  // 4. IStateMachineObserver::onTransition 内重入调用 stop()：不得继续进入目标状态
  {
    // 指向状态机实例的裸指针，供观测器回调重入调用
    StateMachine* raw_sm = nullptr;
    // 记录源状态退出次数
    int a_exit_count = 0;
    // 记录目标子状态进入次数
    int child_enter_count = 0;
    // 记录转移回调触发次数
    int transition_cb_count = 0;
    // 记录重入调用 stop() 的返回码
    ErrorCode stop_rc = ErrorCode::InternalError;
    // 记录目标复合状态进出回调轨迹的数组
    std::vector<std::string> b_comp_trace;

    // 在状态转移完成回调中触发停止的测试观测器
    class StopOnTransitionObserver : public IStateMachineObserver {
     public:
      // 构造观测器并绑定状态机指针与计数输出
      StopOnTransitionObserver(StateMachine** sm_ptr,
                               int* cb_cnt,
                               ErrorCode* rc_out)
          : sm_ptr_(sm_ptr), cb_cnt_(cb_cnt), rc_out_(rc_out) {}

      // 收到转移通知时重入停止状态机
      void onTransition(const TransitionRecord&) override {
        ++(*cb_cnt_);
        if (*sm_ptr_ != nullptr) {
          *rc_out_ = (*sm_ptr_)->stop();
        }
      }

     private:
      // 状态机裸指针地址
      StateMachine** sm_ptr_{nullptr};
      // 回调计数指针
      int* cb_cnt_{nullptr};
      // 输出停止返回码指针
      ErrorCode* rc_out_{nullptr};
    };

    // 装配目标为复合状态的状态机以验证停止后目标层均不进入
    StateMachineBuilder builder;
    builder
        .addLambdaState("a",
                        [&](LambdaState& s) {
                          s.onExit([&](StateContext&) { ++a_exit_count; });
                        })
        .addState(std::make_shared<TracingCompositeState>(
            "b_comp", "b_comp/child", HistoryMode::None, &b_comp_trace))
        .addLambdaState(
            "b_comp/child",
            [&](LambdaState& s) {
              s.onEnter([&](StateContext&) { ++child_enter_count; });
            },
            "b_comp")
        .addObserver(std::make_shared<StopOnTransitionObserver>(
            &raw_sm, &transition_cb_count, &stop_rc))
        .setInitialState("a")
        .addTransition("a", "ev.go", "b_comp");

    // 构建并运行状态机，触发 a -> b_comp 转移
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    raw_sm = sm.get();
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    ASSERT_EQ(sm->postEvent("ev.go"), ErrorCode::Ok);
    sm->processEvents();

    EXPECT_EQ(stop_rc, ErrorCode::Ok);
    EXPECT_EQ(transition_cb_count, 1);
    EXPECT_EQ(a_exit_count, 1);
    EXPECT_TRUE(b_comp_trace.empty());
    EXPECT_EQ(child_enter_count, 0);
    EXPECT_FALSE(sm->isRunning());
    EXPECT_TRUE(sm->activeStatePath().empty());
  }
}

// 验证 start() 初始进入回调投递事件且同步 WakeupCallback 调用 processEvents() 不破坏启动栈
TEST(HsmEngineTest, ReentrantStartWakeupProcessEventsPreservesStack) {
  // 指向状态机实例的裸指针，供同步唤醒回调调用
  StateMachine* raw_sm = nullptr;
  // 记录唤醒回调被触发的次数
  int wakeup_count = 0;
  // 记录进入与退出调用顺序的共享轨迹日志
  std::vector<std::string> trace_log;

  // 在启动初始进入时立即投递切出事件的测试复合状态
  class PostOnEnterComposite : public CompositeState {
   public:
    // 构造初始进入投递事件的测试复合状态
    explicit PostOnEnterComposite(std::vector<std::string>* log)
        : CompositeState("comp", "comp/s1", HistoryMode::None), log_(log) {}

    // 进入父状态时立即向队列投递切出事件
    void onEnter(StateContext& ctx) override {
      log_->push_back("enter:comp");
      ctx.postEvent("ev.abort");
    }

    // 退出父状态时记录轨迹
    void onExit(StateContext&) override { log_->push_back("exit:comp"); }

   private:
    // 共享轨迹日志指针
    std::vector<std::string>* log_{nullptr};
  };

  // 配置在同线程内直接驱动事件消费的同步唤醒回调
  StateMachineOptions opts;
  opts.wakeup_callback = [&raw_sm, &wakeup_count]() {
    ++wakeup_count;
    if (raw_sm != nullptr) {
      // 生命周期回调内重入启动必须区别于外部重复启动
      EXPECT_EQ(raw_sm->start(), ErrorCode::InternalError);
      raw_sm->processEvents();
    }
  };

  // 装配以复合状态为初态的状态机
  StateMachineBuilder builder(opts);
  builder.addState(std::make_shared<PostOnEnterComposite>(&trace_log))
      .addState(std::make_shared<LifecycleRecorderState>("comp/s1", &trace_log),
                "comp")
      .addState(std::make_shared<LifecycleRecorderState>("other", &trace_log))
      .setInitialState("comp")
      .addTransition("comp", "ev.abort", "other");

  // 构建并启动状态机
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  raw_sm = sm.get();
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 启动阶段必须完整进入 comp -> comp/s1，同步 WakeupCallback 中的 processEvents() 应被防护跳过
  EXPECT_GE(wakeup_count, 1);
  const std::vector<StateId> expected_start_path{"root", "comp", "comp/s1"};
  EXPECT_EQ(sm->activeStatePath(), expected_start_path);
  EXPECT_EQ(sm->currentLeafState(), "comp/s1");
  const std::vector<std::string> expected_start_trace{"enter:comp",
                                                      "enter:comp/s1"};
  EXPECT_EQ(trace_log, expected_start_trace);

  // 启动完成后手动驱动 processEvents() 应正常消费缓存事件切往 other
  EXPECT_EQ(sm->processEvents(), static_cast<std::size_t>(1));
  EXPECT_EQ(sm->currentLeafState(), "other");
  const std::vector<StateId> expected_after_path{"root", "other"};
  EXPECT_EQ(sm->activeStatePath(), expected_after_path);
  const std::vector<std::string> expected_full_trace{
      "enter:comp", "enter:comp/s1", "exit:comp/s1", "exit:comp",
      "enter:other"};
  EXPECT_EQ(trace_log, expected_full_trace);
}

// 验证已激活的 Deep/Shallow 复合状态在 External 自转移或 switchTask 后恢复最新历史
TEST(HsmEngineTest, ActiveCompositeSelfTransitionRefreshesHistory) {
  // 1. 三层 HistoryMode::Deep 复合状态 C 自转移与 switchTask("C") 均应恢复最新叶子
  {
    // 记录状态进入与退出的共享轨迹日志
    std::vector<std::string> trace_log;
    // 顶层深历史复合状态 C
    std::shared_ptr<TracingCompositeState> comp_c =
        std::make_shared<TracingCompositeState>("C", "C/sub1", HistoryMode::Deep,
                                                &trace_log);

    // 装配包含三层嵌套子状态的深历史测试状态机
    StateMachineBuilder builder;
    builder.addState(comp_c)
        .addState(std::make_shared<TracingCompositeState>(
                      "C/sub1", "C/sub1/leaf1", HistoryMode::None, &trace_log),
                  "C")
        .addState(
            std::make_shared<LifecycleRecorderState>("C/sub1/leaf1", &trace_log),
            "C/sub1")
        .addState(
            std::make_shared<LifecycleRecorderState>("C/sub1/leaf2", &trace_log),
            "C/sub1")
        .addState(std::make_shared<TracingCompositeState>(
                      "C/sub2", "C/sub2/leaf1", HistoryMode::None, &trace_log),
                  "C")
        .addState(
            std::make_shared<LifecycleRecorderState>("C/sub2/leaf1", &trace_log),
            "C/sub2")
        .addState(
            std::make_shared<LifecycleRecorderState>("C/sub2/leaf2", &trace_log),
            "C/sub2")
        .addState(
            std::make_shared<LifecycleRecorderState>("outside", &trace_log))
        .setInitialState("C")
        .addTransition("C/sub1/leaf1", "ev.to_sub2_leaf2", "C/sub2/leaf2")
        .addTransition("C/sub2/leaf2", "ev.to_sub1_leaf2", "C/sub1/leaf2")
        .addTransition("C", "ev.leave", "outside")
        .addTransition("outside", "ev.enter_c", "C")
        .addTransition(
            TransitionRule("C", "ev.self_c", "C", TransitionKind::External));

    // 构建并启动状态机
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "C/sub1/leaf1");

    // 先离开再重入 C，制造旧的深历史缓存 C/sub1/leaf1
    ASSERT_EQ(sm->postEvent("ev.leave"), ErrorCode::Ok);
    ASSERT_EQ(sm->postEvent("ev.enter_c"), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "C/sub1/leaf1");

    // 切换到 C/sub2/leaf2 后触发 External 自转移 C -> C，必须恢复最新 C/sub2/leaf2
    ASSERT_EQ(sm->postEvent("ev.to_sub2_leaf2"), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "C/sub2/leaf2");

    // 记录自转移前世代号与取消令牌以验证确实发生退出与重入
    const ExecutionEpoch epoch_before = comp_c->last_epoch;
    const CancelToken token_before = comp_c->last_cancel_token;
    trace_log.clear();
    ASSERT_EQ(sm->postEvent("ev.self_c"), ErrorCode::Ok);
    sm->processEvents();

    EXPECT_EQ(sm->currentLeafState(), "C/sub2/leaf2");
    EXPECT_TRUE(token_before.isCancelled());
    EXPECT_GT(comp_c->last_epoch, epoch_before);
    const std::vector<std::string> expected_deep_trace{
        "exit:C/sub2/leaf2", "exit:C/sub2", "exit:C",
        "enter:C",           "enter:C/sub2", "enter:C/sub2/leaf2"};
    EXPECT_EQ(trace_log, expected_deep_trace);

    // 转移到 C/sub1/leaf2 后通过 switchTask("C", Graceful) 重入自身，必须恢复最新 C/sub1/leaf2
    ASSERT_EQ(sm->postEvent("ev.to_sub1_leaf2"), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "C/sub1/leaf2");

    ASSERT_EQ(sm->switchTask("C", PreemptPolicy::Graceful), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "C/sub1/leaf2");
  }

  // 2. 三层 HistoryMode::Shallow 复合状态 C 自转移与 switchTask("C") 均应恢复最新直接子状态
  {
    // 记录状态进入与退出的共享轨迹日志
    std::vector<std::string> trace_log;

    // 装配包含三层嵌套子状态的浅历史测试状态机
    StateMachineBuilder builder;
    builder
        .addState(std::make_shared<TracingCompositeState>(
            "C", "C/sub1", HistoryMode::Shallow, &trace_log))
        .addState(std::make_shared<TracingCompositeState>(
                      "C/sub1", "C/sub1/leaf1", HistoryMode::None, &trace_log),
                  "C")
        .addState(
            std::make_shared<LifecycleRecorderState>("C/sub1/leaf1", &trace_log),
            "C/sub1")
        .addState(std::make_shared<TracingCompositeState>(
                      "C/sub2", "C/sub2/leaf1", HistoryMode::None, &trace_log),
                  "C")
        .addState(
            std::make_shared<LifecycleRecorderState>("C/sub2/leaf1", &trace_log),
            "C/sub2")
        .addState(
            std::make_shared<LifecycleRecorderState>("C/sub2/leaf2", &trace_log),
            "C/sub2")
        .setInitialState("C")
        .addTransition("C/sub1/leaf1", "ev.to_sub2_leaf2", "C/sub2/leaf2")
        .addTransition("C/sub2/leaf1", "ev.to_leaf2", "C/sub2/leaf2")
        .addTransition(
            TransitionRule("C", "ev.self_c", "C", TransitionKind::External));

    // 构建并启动状态机
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "C/sub1/leaf1");

    // 切换到 C/sub2/leaf2 后触发 C -> C：Shallow 应记住 C/sub2 并进入其默认子状态 C/sub2/leaf1
    ASSERT_EQ(sm->postEvent("ev.to_sub2_leaf2"), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "C/sub2/leaf2");

    trace_log.clear();
    ASSERT_EQ(sm->postEvent("ev.self_c"), ErrorCode::Ok);
    sm->processEvents();

    EXPECT_EQ(sm->currentLeafState(), "C/sub2/leaf1");
    const std::vector<std::string> expected_shallow_trace{
        "exit:C/sub2/leaf2", "exit:C/sub2", "exit:C",
        "enter:C",           "enter:C/sub2", "enter:C/sub2/leaf1"};
    EXPECT_EQ(trace_log, expected_shallow_trace);

    // 再次进入 C/sub2/leaf2 后触发 switchTask("C", Graceful)，同样应进入 C/sub2/leaf1
    ASSERT_EQ(sm->postEvent("ev.to_leaf2"), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "C/sub2/leaf2");
    ASSERT_EQ(sm->switchTask("C", PreemptPolicy::Graceful), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "C/sub2/leaf1");
  }
}

// 验证 MockClock 从 TimePoint{} 起步且首次 tick() 前推进 25ms 时的 dt 计算精度
TEST(HsmEngineTest, FirstTickDeltaTimeFromZeroMockClock) {
  // 创建从零时刻 TimePoint{} 起步的模拟时钟
  std::shared_ptr<MockClock> mock_clock =
      std::make_shared<MockClock>(TimePoint());
  // 记录每次 onUpdate 实际收到的时间步长 dt
  std::vector<Duration> observed_dts;

  // 配置状态机使用从零时刻起步的模拟时钟
  StateMachineOptions opts;
  opts.clock = mock_clock;

  // 装配单状态工作流用于观测每次 tick 的 dt 值
  StateMachineBuilder builder(opts);
  builder
      .addLambdaState("worker",
                      [&observed_dts](LambdaState& s) {
                        s.onUpdate([&observed_dts](StateContext&, Duration dt) {
                          observed_dts.push_back(dt);
                          return UpdateResult::Idle;
                        });
                      })
      .setInitialState("worker");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 启动后首次 tick() 前先推进 25ms，首帧 dt 必须精确等于 25ms
  mock_clock->advance(std::chrono::milliseconds(25));
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  ASSERT_EQ(observed_dts.size(), static_cast<std::size_t>(1));
  EXPECT_EQ(observed_dts[0], std::chrono::milliseconds(25));

  // 继续推进 10ms 后再次 tick()，第二帧 dt 必须为 10ms
  mock_clock->advance(std::chrono::milliseconds(10));
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  ASSERT_EQ(observed_dts.size(), static_cast<std::size_t>(2));
  EXPECT_EQ(observed_dts[1], std::chrono::milliseconds(10));

  // 停止期间时钟流逝 100ms 不应计入重启后的首次 tick() dt
  ASSERT_EQ(sm->stop(), ErrorCode::Ok);
  mock_clock->advance(std::chrono::milliseconds(100));
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  mock_clock->advance(std::chrono::milliseconds(15));
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  ASSERT_EQ(observed_dts.size(), static_cast<std::size_t>(3));
  EXPECT_EQ(observed_dts[2], std::chrono::milliseconds(15));

  // 重置并重新启动后立即 tick()（未推进时钟），dt 应为 0
  ASSERT_EQ(sm->reset(), ErrorCode::Ok);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  ASSERT_EQ(observed_dts.size(), static_cast<std::size_t>(4));
  EXPECT_EQ(observed_dts[3], Duration::zero());
}

// 验证普通优先级下全局通配规则无条件优先于子状态局部规则，且守卫拒绝时可回退至子状态
TEST(HsmEngineTest, GlobalRuleOverridesChildRegardlessOfPriority) {
  // 1. 同事件下 Normal 优先级事件应命中全局抢占规则而非子状态局部规则
  {
    // 记录状态进入与退出的共享轨迹日志
    std::vector<std::string> trace_log;
    // 构建同时存在子状态局部规则与全局抢占规则的状态机
    StateMachineBuilder builder;
    builder
        .addState(std::make_shared<TracingCompositeState>(
            "op", "op/moving", HistoryMode::None, &trace_log))
        .addState(
            std::make_shared<LifecycleRecorderState>("op/moving", &trace_log),
            "op")
        .addState(std::make_shared<LifecycleRecorderState>("sub_recover",
                                                           &trace_log))
        .addState(
            std::make_shared<LifecycleRecorderState>("estop", &trace_log))
        .setInitialState("op")
        .addTransition("op/moving", "ev.estop", "sub_recover")
        .addGlobalTransition("ev.estop", "estop");

    // 构建并启动状态机实例
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    // 投递默认 Normal 优先级急停事件，必须抢占至 estop 而非被子状态吞没
    ASSERT_EQ(sm->postEvent("ev.estop", EventPriority::Normal), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "estop");
  }

  // 2. 全局规则守卫返回 false 时，事件应继续回退冒泡至子状态局部规则处理
  {
    // 控制全局抢占规则守卫是否放行的开关
    bool allow_global = false;
    // 记录状态进出轨迹的数组
    std::vector<std::string> trace_log;
    // 构建带守卫全局规则与子状态局部规则的状态机
    StateMachineBuilder builder;
    builder
        .addState(std::make_shared<TracingCompositeState>(
            "op", "op/moving", HistoryMode::None, &trace_log))
        .addState(
            std::make_shared<LifecycleRecorderState>("op/moving", &trace_log),
            "op")
        .addState(std::make_shared<LifecycleRecorderState>("sub_recover",
                                                           &trace_log))
        .addState(
            std::make_shared<LifecycleRecorderState>("estop", &trace_log))
        .setInitialState("op")
        .addTransition("op/moving", "ev.estop", "sub_recover")
        .addGlobalTransition(
            "ev.estop", "estop",
            [&allow_global](const StateContext&, const Event&) {
              return allow_global;
            });

    // 构建并启动状态机实例
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    // 全局守卫拒绝时应由子状态规则处理并进入 sub_recover
    ASSERT_EQ(sm->postEvent("ev.estop", EventPriority::Low), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "sub_recover");
  }
}

// 验证 Local 转移从父状态指向当前活跃子状态时仅退出重进子状态而保持父状态激活
TEST(HsmEngineTest, LocalTransitionToActiveDescendantReentersChild) {
  // 1. 两层复合状态 mission 激活于 mission/p2 时触发 Local(mission -> mission/p2)
  {
    // 记录状态进出顺序的轨迹数组
    std::vector<std::string> trace_log;
    // 顶层复合状态 mission
    std::shared_ptr<TracingCompositeState> mission =
        std::make_shared<TracingCompositeState>(
            "mission", "mission/p2", HistoryMode::None, &trace_log);
    // 目标子状态 mission/p2
    std::shared_ptr<LifecycleRecorderState> p2 =
        std::make_shared<LifecycleRecorderState>("mission/p2", &trace_log);

    // 装配包含父到子 Local 转移规则的状态机
    StateMachineBuilder builder;
    builder.addState(mission)
        .addState(p2, "mission")
        .setInitialState("mission")
        .addTransition(TransitionRule("mission", "ev.local_p2", "mission/p2",
                                      TransitionKind::Local));

    // 构建并启动状态机实例
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "mission/p2");

    // 记录触发 Local 转移前父与子的世代号与取消令牌
    const ExecutionEpoch mission_epoch_before = mission->last_epoch;
    const ExecutionEpoch p2_epoch_before = p2->last_epoch;
    const CancelToken p2_token_before = p2->last_cancel_token;
    trace_log.clear();

    // 触发 Local(mission -> mission/p2)：父状态不退出，子状态应退出并重进
    ASSERT_EQ(sm->postEvent("ev.local_p2"), ErrorCode::Ok);
    sm->processEvents();

    const std::vector<std::string> expected_trace{"exit:mission/p2",
                                                  "enter:mission/p2"};
    EXPECT_EQ(trace_log, expected_trace);
    EXPECT_EQ(mission->last_epoch, mission_epoch_before);
    EXPECT_FALSE(mission->last_cancel_token.isCancelled());
    EXPECT_GT(p2->last_epoch, p2_epoch_before);
    EXPECT_TRUE(p2_token_before.isCancelled());
    EXPECT_EQ(sm->currentLeafState(), "mission/p2");
  }

  // 2. 三层结构 Local(op -> op/sub/a2) 应保留 op 与 op/sub，同时叶子 Local 自转移保持不退出
  {
    // 记录三层结构下进出轨迹的数组
    std::vector<std::string> trace_log;
    // 顶层复合状态 op
    std::shared_ptr<TracingCompositeState> op =
        std::make_shared<TracingCompositeState>("op", "op/sub",
                                                HistoryMode::None, &trace_log);
    // 二级复合状态 op/sub
    std::shared_ptr<TracingCompositeState> op_sub =
        std::make_shared<TracingCompositeState>("op/sub", "op/sub/a1",
                                                HistoryMode::None, &trace_log);
    // 三级叶子状态 a1
    std::shared_ptr<LifecycleRecorderState> a1 =
        std::make_shared<LifecycleRecorderState>("op/sub/a1", &trace_log);
    // 三级叶子状态 a2
    std::shared_ptr<LifecycleRecorderState> a2 =
        std::make_shared<LifecycleRecorderState>("op/sub/a2", &trace_log);

    // 装配三层复合状态机验证非重叠兄弟转移与叶子 Local 自转移
    StateMachineBuilder builder;
    builder.addState(op)
        .addState(op_sub, "op")
        .addState(a1, "op/sub")
        .addState(a2, "op/sub")
        .setInitialState("op")
        .addTransition(TransitionRule("op", "ev.to_a2", "op/sub/a2",
                                      TransitionKind::Local))
        .addTransition(TransitionRule("op/sub/a2", "ev.leaf_local", "op/sub/a2",
                                      TransitionKind::Local));

    // 构建并启动状态机实例
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    // 从 op/sub/a1 触发 Local(op -> op/sub/a2)：op 与 op/sub 均保持激活
    trace_log.clear();
    ASSERT_EQ(sm->postEvent("ev.to_a2"), ErrorCode::Ok);
    sm->processEvents();
    const std::vector<std::string> expected_cross_trace{"exit:op/sub/a1",
                                                        "enter:op/sub/a2"};
    EXPECT_EQ(trace_log, expected_cross_trace);
    EXPECT_EQ(sm->currentLeafState(), "op/sub/a2");

    // 叶子自身上的 Local(a2 -> a2) 语义等同内部保留，不应退出与重进
    const ExecutionEpoch a2_epoch_before = a2->last_epoch;
    trace_log.clear();
    ASSERT_EQ(sm->postEvent("ev.leaf_local"), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_TRUE(trace_log.empty());
    EXPECT_EQ(a2->last_epoch, a2_epoch_before);
  }
}

// 验证回调内重入 start/tick/processEvents、观测器/拦截器自注销以及全部回调异常隔离
TEST(HsmEngineTest, ReentrantGuardSelfRemovalAndExceptionIsolation) {
  // 1. onUpdate 内重入 tick/processEvents/stop/start 以及观测器/拦截器自注销
  {
    // 指向状态机实例的裸指针
    StateMachine* raw_sm = nullptr;
    // 重入 start 返回码
    ErrorCode reentrant_start_rc = ErrorCode::Ok;
    // 重入 tick 返回码
    ErrorCode reentrant_tick_rc = ErrorCode::InternalError;
    // 重入 processEvents 处理数
    std::size_t reentrant_proc_cnt = 99;

    // 首次进入状态后自动注销自身的测试观测器
    class SelfRemovingObserver : public IStateMachineObserver {
     public:
      // 构造自注销观测器
      SelfRemovingObserver(StateMachine** sm,
                           std::shared_ptr<SelfRemovingObserver>* self_ptr)
          : sm_(sm), self_(self_ptr) {}

      // 状态进入回调中注销自身
      void onStateEnter(const StateId&, TimePoint) override {
        ++calls;
        if (*sm_ != nullptr && self_ != nullptr) {
          (*sm_)->removeObserver(*self_);
        }
      }

      // 状态机指针地址
      StateMachine** sm_;
      // 自身共享指针地址
      std::shared_ptr<SelfRemovingObserver>* self_;
      // 回调执行计数
      int calls{0};
    };

    // 首次拦截后自动注销自身的测试拦截器
    class SelfRemovingInterceptor : public ITransitionInterceptor {
     public:
      // 构造自注销拦截器
      SelfRemovingInterceptor(StateMachine** sm,
                              std::shared_ptr<SelfRemovingInterceptor>* self_ptr)
          : sm_(sm), self_(self_ptr) {}

      // 首次否决全局转移并注销自身
      InterceptDecision beforeTransition(const TransitionRule&,
                                         const StateContext&,
                                         const Event&) override {
        ++calls;
        if (*sm_ != nullptr && self_ != nullptr) {
          (*sm_)->removeInterceptor(*self_);
        }
        return InterceptDecision(false, "veto_once");
      }

      // 状态机指针地址
      StateMachine** sm_;
      // 自身共享指针地址
      std::shared_ptr<SelfRemovingInterceptor>* self_;
      // 拦截器调用计数
      int calls{0};
    };

    std::shared_ptr<SelfRemovingObserver> self_obs;
    self_obs = std::make_shared<SelfRemovingObserver>(&raw_sm, &self_obs);
    std::shared_ptr<SelfRemovingInterceptor> self_inc;
    self_inc = std::make_shared<SelfRemovingInterceptor>(&raw_sm, &self_inc);

    StateMachineBuilder builder;
    builder
        .addLambdaState("a",
                        [&](LambdaState& s) {
                          s.onUpdate([&](StateContext&, Duration) {
                            if (raw_sm != nullptr) {
                              reentrant_tick_rc = raw_sm->tick();
                              reentrant_proc_cnt = raw_sm->processEvents(10);
                              raw_sm->stop();
                              reentrant_start_rc = raw_sm->start();
                            }
                            return UpdateResult::Idle;
                          });
                        })
        .addLambdaState("b", [](LambdaState&) {})
        .addObserver(self_obs)
        .setInitialState("a")
        .addGlobalTransition("ev.global_b", "b");

    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    raw_sm = sm.get();
    sm->addInterceptor(self_inc);
    sm->removeObserver(nullptr);
    sm->removeInterceptor(nullptr);
    sm->setWakeupCallback([]() { throw std::runtime_error("wakeup boom"); });

    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    EXPECT_EQ(self_obs->calls, 1);

    // 首次全局转移被自注销拦截器拒绝
    ASSERT_EQ(sm->postEvent("ev.global_b"), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(self_inc->calls, 1);
    EXPECT_EQ(sm->currentLeafState(), "a");

    // 再次全局转移放行，且自注销观测器不重复触发
    ASSERT_EQ(sm->postEvent("ev.global_b"), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "b");
    EXPECT_EQ(self_obs->calls, 1);

    // 切回 a 后触发 onUpdate 内部重入 stop 与 start
    ASSERT_EQ(sm->switchTask("a"), ErrorCode::Ok);
    sm->processEvents();
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(reentrant_tick_rc, ErrorCode::Ok);
    EXPECT_EQ(reentrant_proc_cnt, static_cast<std::size_t>(0));
    EXPECT_EQ(reentrant_start_rc, ErrorCode::InternalError);
    EXPECT_FALSE(sm->isRunning());
  }

  // 2. 全部回调（含标准异常与非标准整型异常）异常隔离验证
  {
    // 所有方法均抛出非标准异常的观测器
    class ThrowingObserver : public IStateMachineObserver {
     public:
      // 抛出异常的进入通知
      void onStateEnter(const StateId&, TimePoint) override { throw 1; }
      // 抛出异常的退出通知
      void onStateExit(const StateId&, TimePoint) override { throw 2; }
      // 抛出异常的转移通知
      void onTransition(const TransitionRecord&) override { throw 3; }
      // 抛出异常的拒绝通知
      void onTransitionRejected(const TransitionRecord&) override { throw 4; }
      // 抛出异常的抢占通知
      void onPreemptStart(const StateId&,
                          const StateId&,
                          const std::string&) override {
        throw 5;
      }
      // 抛出异常的超时通知
      void onTimeout(const StateId&, Duration) override { throw 6; }
      // 抛出异常的错误通知
      void onError(ErrorCode, const std::string&) override { throw 7; }
    };

    // 抛出标准或非标准异常的拦截器
    class ThrowingInterceptor : public ITransitionInterceptor {
     public:
      // 构造异常拦截器
      explicit ThrowingInterceptor(bool use_non_std) : non_std_(use_non_std) {}

      // 抛出异常以测试引擎拦截隔离
      InterceptDecision beforeTransition(const TransitionRule&,
                                         const StateContext&,
                                         const Event&) override {
        if (non_std_) {
          throw 42;
        }
        throw std::runtime_error("interceptor boom");
      }

      // 是否抛出非标准异常
      bool non_std_;
    };

    StateMachineBuilder builder;
    builder
        .addLambdaState(
            "s1",
            [](LambdaState& s) {
              s.onEnter([](StateContext&) {
                 throw std::runtime_error("enter boom");
               })
                  .onUpdate([](StateContext&, Duration) -> UpdateResult {
                    throw std::runtime_error("update boom");
                  })
                  .onExit([](StateContext&) { throw 99; })
                  .preemptable([](const StateContext&) -> bool {
                    throw std::runtime_error("preemptable boom");
                  })
                  .onPreemptRequested(
                      [](StateContext&, const std::string&) -> PreemptAck {
                        throw std::runtime_error("preempt req boom");
                      })
                  .onPreemptUpdate(
                      [](StateContext&, Duration) -> PreemptCleanupStatus {
                        throw 88;
                      });
            })
        .addLambdaState(
            "s2",
            [](LambdaState& s) {
              s.onEnter([](StateContext&) { throw 11; })
                  .onUpdate([](StateContext&, Duration) -> UpdateResult {
                    throw 22;
                  })
                  .onExit([](StateContext&) {
                    throw std::runtime_error("exit boom");
                  })
                  .preemptable([](const StateContext&) -> bool { throw 33; })
                  .onPreemptRequested(
                      [](StateContext&, const std::string&) -> PreemptAck {
                        throw 44;
                      })
                  .onPreemptUpdate(
                      [](StateContext&, Duration) -> PreemptCleanupStatus {
                        throw 77;
                      });
            })
        .addLambdaState(
            "s3",
            [](LambdaState& s) {
              s.onPreemptRequested(
                  [](StateContext&, const std::string&) -> PreemptAck {
                    throw std::runtime_error("s3 preempt req boom");
                  });
            })
        .addLambdaState(
            "s4",
            [](LambdaState& s) {
              s.onPreemptRequested(
                   [](StateContext&, const std::string&) -> PreemptAck {
                     return PreemptAck::AsyncCleanup;
                   })
                  .onPreemptUpdate(
                      [](StateContext&, Duration) -> PreemptCleanupStatus {
                        throw 88;
                      });
            })
        .addObserver(std::make_shared<ThrowingObserver>())
        .setInitialState("s1")
        .addTransition("s1", "ev.guard_boom", "s2",
                       [](const StateContext&, const Event&) -> bool {
                         throw std::runtime_error("guard std");
                       })
        .addTransition(
            "s1", "ev.guard_boom2", "s2",
            [](const StateContext&, const Event&) -> bool { throw 55; })
        .addTransition("s2", "ev.back", "s1", nullptr,
                       [](StateContext&, const Event&) { throw 66; })
        .onFail("s1", "s2", nullptr, [](StateContext&, const Event&) {
          throw std::runtime_error("action std");
        });

    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    // 守卫抛异常视为 false 并保持在 s1
    ASSERT_EQ(sm->postEvent("ev.guard_boom"), ErrorCode::Ok);
    ASSERT_EQ(sm->postEvent("ev.guard_boom2"), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "s1");

    // isPreemptable 抛异常视为不可抢占并拒绝切换
    std::future<ErrorCode> rej_fut =
        sm->switchTaskAsync("s2", PreemptPolicy::Graceful);
    sm->processEvents();
    EXPECT_EQ(rej_fut.get(), ErrorCode::PreemptRejected);
    EXPECT_EQ(sm->currentLeafState(), "s1");

    // 触发 onUpdate 抛标准异常 -> 走 onFail 动作抛异常并切换到 s2
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "s2");

    // s2 周期更新抛非标准异常并返回 Failed，ev.back 动作抛异常回退 s1
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    ASSERT_EQ(sm->postEvent("ev.back"), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "s1");

    // ForceImmediate 从 s1 切到 s3（onPreemptRequested 抛异常回退 Immediate），再切到 s4（onPreemptUpdate 抛异常完成退出）
    EXPECT_EQ(sm->switchTask("s3", PreemptPolicy::ForceImmediate),
              ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "s3");

    EXPECT_EQ(sm->switchTask("s4", PreemptPolicy::Graceful), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "s4");

    std::future<ErrorCode> s4_fut =
        sm->switchTaskAsync("s2", PreemptPolicy::Graceful);
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(s4_fut.get(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "s2");

    // 拦截器抛出标准异常与非标准异常均视为拒绝且不崩溃
    std::shared_ptr<ThrowingInterceptor> std_inc =
        std::make_shared<ThrowingInterceptor>(false);
    sm->addInterceptor(std_inc);
    ASSERT_EQ(sm->postEvent("ev.back"), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "s2");

    sm->removeInterceptor(std_inc);
    sm->addInterceptor(std::make_shared<ThrowingInterceptor>(true));
    ASSERT_EQ(sm->postEvent("ev.back"), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(sm->currentLeafState(), "s2");
  }
}

// 回归验证子状态向父复合状态发起 Local 转移时行为不随 initial_child 变化（Bug 3）
TEST(HsmEngineTest, LocalTransitionChildToParentConsistency) {
  // 测试辅助函数：构造带指定 initial_child 的 Comp 复合状态并触发 Comp/Sub1 -> Comp 的 Local 转移
  auto run_case = [](const StateId& initial_child) {
    // 生命周期进出轨迹记录列表
    std::vector<std::string> trace_log;
    // 顶层复合状态 Comp
    std::shared_ptr<TracingCompositeState> comp =
        std::make_shared<TracingCompositeState>(
            "Comp", initial_child, HistoryMode::None, &trace_log);
    // 第一个子状态 Comp/Sub1
    std::shared_ptr<LifecycleRecorderState> sub1 =
        std::make_shared<LifecycleRecorderState>("Comp/Sub1", &trace_log);
    // 第二个子状态 Comp/Sub2
    std::shared_ptr<LifecycleRecorderState> sub2 =
        std::make_shared<LifecycleRecorderState>("Comp/Sub2", &trace_log);

    StateMachineBuilder builder;
    builder.addState(comp)
        .addState(sub1, "Comp")
        .addState(sub2, "Comp")
        .setInitialState("Comp")
        .addTransition("Comp/Sub2", "ev.to_sub1", "Comp/Sub1")
        .addTransition(TransitionRule("Comp/Sub1", "ev.to_parent", "Comp",
                                      TransitionKind::Local));

    std::unique_ptr<StateMachine> sm = builder.build();
    EXPECT_NE(sm, nullptr);
    EXPECT_EQ(sm->start(), ErrorCode::Ok);
    if (sm->currentLeafState() != "Comp/Sub1") {
      EXPECT_EQ(sm->postEvent("ev.to_sub1"), ErrorCode::Ok);
      sm->processEvents();
    }
    EXPECT_EQ(sm->currentLeafState(), "Comp/Sub1");
    // 转移前父复合状态 Comp 的执行世代号
    const ExecutionEpoch comp_epoch_before = comp->last_epoch;

    trace_log.clear();
    EXPECT_EQ(sm->postEvent("ev.to_parent"), ErrorCode::Ok);
    sm->processEvents();
    EXPECT_EQ(comp->last_epoch, comp_epoch_before);
    EXPECT_FALSE(comp->last_cancel_token.isCancelled());
    // 在状态机析构触发停机退出前拷贝转移轨迹
    const std::vector<std::string> captured = trace_log;
    sm.reset();
    return captured;
  };

  // 1. initial_child 为 Comp/Sub1 时，Comp 保持活跃且 Comp/Sub1 应一致地退出并重进
  const std::vector<std::string> trace_sub1 = run_case("Comp/Sub1");
  const std::vector<std::string> expected_sub1{"exit:Comp/Sub1",
                                               "enter:Comp/Sub1"};
  EXPECT_EQ(trace_sub1, expected_sub1);

  // 2. initial_child 为 Comp/Sub2 时，Comp 保持活跃且 Comp/Sub1 退出后进入 Comp/Sub2
  const std::vector<std::string> trace_sub2 = run_case("Comp/Sub2");
  const std::vector<std::string> expected_sub2{"exit:Comp/Sub1",
                                               "enter:Comp/Sub2"};
  EXPECT_EQ(trace_sub2, expected_sub2);
}

}  // 结束匿名命名空间
}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
