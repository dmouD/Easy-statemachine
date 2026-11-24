#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <future>
#include <memory>
#include <string>
#include <vector>

#include "core_e2e_fixtures.hpp"
#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/clock.hpp"
#include "easy_sm/core/hooks.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/state.hpp"
#include "easy_sm/core/state_machine.hpp"
#include "easy_sm/core/task_registry.hpp"
#include "easy_sm/core/transition.hpp"
#include "easy_sm/core/types.hpp"
#include "easy_sm/core/visualizer.hpp"

namespace {

using namespace easy_sm::core;
using namespace easy_sm_e2e;

// 验证层次化事件冒泡与子状态规则覆盖父状态规则（用例 T1-F06-01）
TEST(Tier1_F06_HsmEngine, T1_F06_01_BubblingAndChildOverride) {
  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addCompositeState("op", "op/patrol")
      .addCompositeState("op/patrol", "op/patrol/moving", HistoryMode::None,
                         "op")
      .addLambdaState("op/patrol/moving", [](LambdaState&) {}, "op/patrol")
      .addLambdaState("op/patrol/paused", [](LambdaState&) {}, "op/patrol")
      .addLambdaState("op/other", [](LambdaState&) {}, "op")
      .addLambdaState("charging", [](LambdaState&) {})
      .setInitialState("op")
      .addTransition("op", "ev.batt", "charging")
      .addTransition("op", "ev.step", "op/other")
      .addTransition("op/patrol/moving", "ev.step", "op/patrol/paused");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "op/patrol/moving");

  // 子状态优先响应 ev.step，不冒泡到 op
  ASSERT_EQ(sm->postEvent("ev.step"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "op/patrol/paused");

  // 子状态未处理 ev.batt，向上冒泡由 op 处理
  ASSERT_EQ(sm->postEvent("ev.batt"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "charging");
}

// 验证全局抢占转移规则优先于子状态局部规则（用例 T1-F06-02）
TEST(Tier1_F06_HsmEngine, T1_F06_02_GlobalOverrideRule) {
  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addCompositeState("op", "op/moving")
      .addLambdaState("op/moving", [](LambdaState&) {}, "op")
      .addLambdaState("sub_recover", [](LambdaState&) {})
      .addLambdaState("estop", [](LambdaState&) {})
      .setInitialState("op")
      .addTransition("op/moving", "ev.estop", "sub_recover")
      .addGlobalTransition("ev.estop", "estop");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.estop"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "estop");
}

// 验证 None、Shallow 与 Deep 三种历史恢复模式行为（用例 T1-F06-03）
TEST(Tier1_F06_HsmEngine, T1_F06_03_HistoryModes) {
  // 按指定历史模式构造并运行同一拓扑的辅助函数
  auto run_mode = [](HistoryMode op_mode, HistoryMode sub_mode) -> StateId {
    // 状态机构建器实例
    StateMachineBuilder builder;
    builder.addCompositeState("op", "op/sub", op_mode)
        .addCompositeState("op/sub", "op/sub/s1", sub_mode, "op")
        .addLambdaState("op/sub/s1", [](LambdaState&) {}, "op/sub")
        .addLambdaState("op/sub/s2", [](LambdaState&) {}, "op/sub")
        .addLambdaState("idle", [](LambdaState&) {})
        .setInitialState("op")
        .addTransition("op/sub/s1", "ev.to_s2", "op/sub/s2")
        .addTransition("op", "ev.leave", "idle")
        .addTransition("idle", "ev.return", "op");

    // 构建后的状态机实例
    std::unique_ptr<StateMachine> sm = builder.build();
    EXPECT_NE(sm, nullptr);
    EXPECT_EQ(sm->start(), ErrorCode::Ok);
    EXPECT_EQ(sm->postEvent("ev.to_s2"), ErrorCode::Ok);
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "op/sub/s2");

    EXPECT_EQ(sm->postEvent("ev.leave"), ErrorCode::Ok);
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "idle");

    EXPECT_EQ(sm->postEvent("ev.return"), ErrorCode::Ok);
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
    return sm->currentLeafState();
  };

  EXPECT_EQ(run_mode(HistoryMode::None, HistoryMode::None), "op/sub/s1");
  EXPECT_EQ(run_mode(HistoryMode::Shallow, HistoryMode::None), "op/sub/s1");
  EXPECT_EQ(run_mode(HistoryMode::Deep, HistoryMode::None), "op/sub/s2");
}

// 验证跨分支 LCA 转移严格按退出-动作-进入顺序执行（用例 T1-F06-04）
TEST(Tier1_F06_HsmEngine, T1_F06_04_LcaExitActionEnterOrdering) {
  // 共享执行顺序日志向量
  std::shared_ptr<std::vector<std::string> > seq =
      std::make_shared<std::vector<std::string> >();

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addCompositeState("A", "A/A1")
      .addCompositeState("A/A1", "A/A1/A1a", HistoryMode::None, "A")
      .addState(std::make_shared<TraceState>("A/A1/A1a", seq), "A/A1")
      .addCompositeState("A/B", "A/B/B1", HistoryMode::None, "A")
      .addState(std::make_shared<TraceState>("A/B/B1", seq), "A/B")
      .setInitialState("A")
      .addTransition(TransitionRule(
          "A/A1/A1a", "ev.cross", "A/B/B1", TransitionKind::External, nullptr,
          [seq](StateContext&, const Event&) { seq->push_back("action"); }));

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.cross"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);

  // 预期的跨分支转移调用顺序
  const std::vector<std::string> expected = {
      "onEnter:A/A1/A1a", "onExit:A/A1/A1a", "action", "onEnter:A/B/B1"};
  // 同时验证父复合状态未发生额外退出或进入
  // 若使用 TraceState 挂载在 A 上也可进一步断言，这里再额外验证路径
  EXPECT_EQ(*seq, expected);
  EXPECT_EQ(sm->activeStatePath(),
            (std::vector<StateId>{"root", "A", "A/B", "A/B/B1"}));
}

// 验证 Internal 内部转移与 Local 局部转移语义（用例 T1-F06-05）
TEST(Tier1_F06_HsmEngine, T1_F06_05_InternalAndLocalTransitions) {
  // 共享执行顺序日志向量
  std::shared_ptr<std::vector<std::string> > seq =
      std::make_shared<std::vector<std::string> >();
  // 复合状态 A 进入计数
  int a_enter = 0;
  // 复合状态 A 退出计数
  int a_exit = 0;

  // 自定义记录进入退出的复合状态类
  class CountingComposite : public CompositeState {
   public:
    // 构造函数传入计数引用
    CountingComposite(StateId id, StateId init_c, int& ent, int& ext)
        : CompositeState(std::move(id), std::move(init_c)),
          ent_(ent),
          ext_(ext) {}
    // 进入状态时递增计数
    void onEnter(StateContext&) override { ++ent_; }
    // 退出状态时递增计数
    void onExit(StateContext&) override { ++ext_; }

   private:
    // 外部进入计数引用
    int& ent_;
    // 外部退出计数引用
    int& ext_;
  };

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<CountingComposite>("A", "A/A1", a_enter,
                                                    a_exit))
      .addState(std::make_shared<TraceState>("A/A1", seq), "A")
      .addState(std::make_shared<TraceState>("A/A2", seq), "A")
      .setInitialState("A")
      .addTransition(TransitionRule(
          "A/A1", "ev.internal", "", TransitionKind::Internal, nullptr,
          [seq](StateContext&, const Event&) { seq->push_back("internal_act"); }))
      .addTransition(TransitionRule("A", "ev.local", "A/A2",
                                    TransitionKind::Local));

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(a_enter, 1);
  EXPECT_EQ(a_exit, 0);

  // 内部转移不触发退出或进入
  ASSERT_EQ(sm->postEvent("ev.internal"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "A/A1");
  EXPECT_EQ(a_enter, 1);
  EXPECT_EQ(a_exit, 0);

  // 局部转移从 A 到 A/A2，A 本身不退出重进
  ASSERT_EQ(sm->postEvent("ev.local"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "A/A2");
  EXPECT_EQ(a_enter, 1);
  EXPECT_EQ(a_exit, 0);

  const std::vector<std::string> expected = {
      "onEnter:A/A1", "internal_act", "onExit:A/A1", "onEnter:A/A2"};
  EXPECT_EQ(*seq, expected);
}

// 验证优先级队列按高优先级先出队且同优先级严格 FIFO（用例 T1-F07-01）
TEST(Tier1_F07_QueueRtcSwitch, T1_F07_01_PriorityOrderingAndFifo) {
  // 记录事件处理顺序的向量
  std::vector<std::string> order;
  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addLambdaState("S", [](LambdaState&) {})
      .setInitialState("S");

  for (const char* ev_name : {"c1", "h1", "n1", "n2", "l1"}) {
    // 当前事件标识副本
    std::string name(ev_name);
    builder.addTransition(TransitionRule(
        "S", name, "", TransitionKind::Internal, nullptr,
        [&order, name](StateContext&, const Event&) { order.push_back(name); }));
  }

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_EQ(sm->postEvent("l1", EventPriority::Low), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("n1", EventPriority::Normal), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("n2", EventPriority::Normal), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("h1", EventPriority::High), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("c1", EventPriority::Critical), ErrorCode::Ok);

  EXPECT_EQ(sm->processEvents(64), 5u);
  const std::vector<std::string> expected = {"c1", "h1", "n1", "n2", "l1"};
  EXPECT_EQ(order, expected);
}

// 验证纯事件驱动 WakeupCallback 与 processEvents 无 tick 流转（用例 T1-F07-02）
TEST(Tier1_F07_QueueRtcSwitch, T1_F07_02_WakeupCallbackAndProcessEvents) {
  // 唤醒回调触发计数
  std::atomic<int> wakeup_count{0};
  // 状态机配置选项
  StateMachineOptions opts;
  opts.wakeup_callback = [&wakeup_count]() { wakeup_count.fetch_add(1); };

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder.addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A")
      .addTransition("A", "ev.next", "B");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.next"), ErrorCode::Ok);
  EXPECT_GE(wakeup_count.load(), 1);
  EXPECT_GE(sm->processEvents(64), 1u);
  EXPECT_EQ(sm->currentLeafState(), "B");
}

// 验证 UpdateResult::Succeeded 与 Failed 自动流转链（用例 T1-F07-03）
TEST(Tier1_F07_QueueRtcSwitch, T1_F07_03_UpdateResultAutoFlow) {
  // 状态 A 更新步数计数
  int a_ticks = 0;
  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addLambdaState("A",
                      [&a_ticks](LambdaState& s) {
                        s.onUpdate([&a_ticks](StateContext&, Duration) {
                          ++a_ticks;
                          return a_ticks == 1 ? UpdateResult::Running
                                              : UpdateResult::Succeeded;
                        });
                      })
      .addLambdaState("B",
                      [](LambdaState& s) {
                        s.onUpdate([](StateContext&, Duration) {
                          return UpdateResult::Failed;
                        });
                      })
      .addLambdaState("C", [](LambdaState&) {})
      .setInitialState("A")
      .onDone("A", "B")
      .onFail("B", "C");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "A");
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "B");
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "C");
}

// 验证 StateConfig::timeout 到期自动触发 onTimeout 转移（用例 T1-F07-04）
TEST(Tier1_F07_QueueRtcSwitch, T1_F07_04_StateTimeoutTransition) {
  // 模拟时钟实例
  std::shared_ptr<MockClock> clock = std::make_shared<MockClock>();
  // 观测器实例
  std::shared_ptr<RecordingObserver> obs =
      std::make_shared<RecordingObserver>();

  // 状态机配置选项
  StateMachineOptions opts;
  opts.clock = clock;

  // 状态 A 超时配置
  StateConfig cfg;
  cfg.timeout = std::chrono::milliseconds(500);

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder.addLambdaState("A", [](LambdaState&) {}, builtin::kRootStateId, cfg)
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A")
      .onTimeout("A", "B")
      .addObserver(obs);

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  clock->advance(std::chrono::milliseconds(500));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "B");
  ASSERT_EQ(obs->timeouts.size(), 1u);
  EXPECT_EQ(obs->timeouts[0], "A");
}

// 验证 switchTaskAsync 携带参数切入目标状态并返回回执（用例 T1-F07-05）
TEST(Tier1_F07_QueueRtcSwitch, T1_F07_05_SwitchTaskAsyncWithParams) {
  // 目标状态读取到的参数值
  int seen_param = 0;
  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B",
                      [&seen_param](LambdaState& s) {
                        s.onEnter([&seen_param](StateContext& ctx) {
                          const Event* trig = ctx.triggerEvent();
                          if (trig != nullptr && trig->payload != nullptr) {
                            seen_param = trig->payload->getOr<int>("speed", 0);
                          }
                        });
                      })
      .setInitialState("A");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 任务参数黑板
  std::shared_ptr<Blackboard> params = Blackboard::createRoot();
  params->set<int>("speed", 88);
  // 异步切换回执 future
  std::future<ErrorCode> fut = sm->switchTaskAsync(
      "B", PreemptPolicy::Graceful, params, "mission");
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(fut.get(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "B");
  EXPECT_EQ(seen_param, 88);
}

// 验证 Graceful 抢占立即确认路径取消旧令牌并完成切换（用例 T1-F08-01）
TEST(Tier1_F08_Preemption, T1_F08_01_GracefulImmediatePreempt) {
  // 状态 A 收到的抢占原因
  std::string seen_reason;
  // 状态 A 的取消令牌副本
  CancelToken token_a;
  // 状态 A 退出计数
  int a_exited = 0;

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addLambdaState(
          "A",
          [&](LambdaState& s) {
            s.onEnter([&](StateContext& ctx) { token_a = ctx.cancelToken(); })
                .onPreemptRequested([&](StateContext&, const std::string& r) {
                  seen_reason = r;
                  return PreemptAck::Immediate;
                })
                .onExit([&](StateContext&) { ++a_exited; });
          })
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->switchTask("B", PreemptPolicy::Graceful, nullptr, "req"),
            ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_TRUE(token_a.isCancelled());
  EXPECT_EQ(seen_reason, "req");
  EXPECT_EQ(a_exited, 1);
  EXPECT_EQ(sm->currentLeafState(), "B");
}

// 验证 AsyncCleanup 多步异步清理微阶段流程（用例 T1-F08-02）
TEST(Tier1_F08_Preemption, T1_F08_02_AsyncCleanupMultiTick) {
  // 异步清理测试状态实例
  std::shared_ptr<AsyncPreemptTestState> state_a =
      std::make_shared<AsyncPreemptTestState>("A", 3, false, true);

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addState(state_a)
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->switchTask("B", PreemptPolicy::Graceful, nullptr, "stop"),
            ErrorCode::Ok);

  // 第 1 个 tick：进入 PendingPreempt，执行第 1 次 onPreemptUpdate
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_TRUE(sm->isPreempting());
  EXPECT_EQ(sm->currentLeafState(), "A");

  // 第 2 个 tick：仍在清理中
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_TRUE(sm->isPreempting());
  EXPECT_EQ(sm->currentLeafState(), "A");

  // 第 3 个 tick：清理返回 CleanedUp，完成退出 A 进入 B
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_FALSE(sm->isPreempting());
  EXPECT_EQ(sm->currentLeafState(), "B");
  EXPECT_EQ(state_a->exit_count, 1);
}

// 验证 RejectIfBusy 策略拒绝抢占不可打断状态（用例 T1-F08-03）
TEST(Tier1_F08_Preemption, T1_F08_03_RejectIfBusyNonPreemptable) {
  // 不可抢占状态实例
  std::shared_ptr<AsyncPreemptTestState> state_a =
      std::make_shared<AsyncPreemptTestState>("A", 1, false, false);

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addState(state_a)
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 异步切换回执 future
  std::future<ErrorCode> fut =
      sm->switchTaskAsync("B", PreemptPolicy::RejectIfBusy);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(fut.get(), ErrorCode::PreemptRejected);
  EXPECT_EQ(sm->currentLeafState(), "A");
  EXPECT_FALSE(state_a->last_token.isCancelled());
}

// 验证 ForceImmediate 策略强制打断不可抢占且需异步清理的状态（用例 T1-F08-04）
TEST(Tier1_F08_Preemption, T1_F08_04_ForceImmediateOverride) {
  // 不可抢占且默认请求异步清理的状态实例
  std::shared_ptr<AsyncPreemptTestState> state_a =
      std::make_shared<AsyncPreemptTestState>("A", 5, false, false);

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addState(state_a)
      .addLambdaState("estop", [](LambdaState&) {})
      .setInitialState("A");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 异步切换回执 future
  std::future<ErrorCode> fut =
      sm->switchTaskAsync("estop", PreemptPolicy::ForceImmediate);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(fut.get(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "estop");
  EXPECT_TRUE(state_a->last_token.isCancelled());
  EXPECT_EQ(state_a->cleanup_ticks_done, 0);
  EXPECT_EQ(state_a->exit_count, 1);
}

// 验证 switchTaskAsync future 在异步清理期间保持未就绪直到清理完成（用例 T1-F08-05）
TEST(Tier1_F08_Preemption, T1_F08_05_SwitchTaskAsyncFutureSync) {
  // 需要 2 步完成异步清理的状态实例
  std::shared_ptr<AsyncPreemptTestState> state_a =
      std::make_shared<AsyncPreemptTestState>("A", 2, false, true);

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addState(state_a)
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 异步切换回执 future
  std::future<ErrorCode> fut = sm->switchTaskAsync("B", PreemptPolicy::Graceful);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(fut.wait_for(std::chrono::milliseconds(0)),
            std::future_status::timeout);

  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(fut.wait_for(std::chrono::milliseconds(0)),
            std::future_status::ready);
  EXPECT_EQ(fut.get(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "B");
}

// 验证 StateMachineBuilder 流式配置与 validate 成功构建（用例 T1-F09-01）
TEST(Tier1_F09_BuilderHooksVisualizers, T1_F09_01_BuilderValidateAndBuild) {
  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addCompositeState("op", "op/idle", HistoryMode::Shallow)
      .addLambdaState("op/idle", [](LambdaState&) {}, "op")
      .addLambdaState("op/work", [](LambdaState&) {}, "op")
      .addLambdaState("fault", [](LambdaState&) {})
      .setInitialState("op")
      .addTransition("op/idle", "ev.work", "op/work")
      .onDone("op/work", "op/idle")
      .onFail("op/work", "fault")
      .onTimeout("op/work", "fault")
      .addGlobalTransition("ev.fault", "fault");

  // 校验错误信息文本
  std::string err;
  EXPECT_EQ(builder.validate(&err), ErrorCode::Ok);
  EXPECT_TRUE(err.empty());
  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  EXPECT_EQ(sm->registeredStates().size(), 4u);
}

// 验证多播观测器接收启动、转移、拒绝、抢占与超时事件（用例 T1-F09-02）
TEST(Tier1_F09_BuilderHooksVisualizers, T1_F09_02_MulticastObservers) {
  // 模拟时钟实例
  std::shared_ptr<MockClock> clock = std::make_shared<MockClock>();
  // 第一个观测器实例
  std::shared_ptr<RecordingObserver> obs1 =
      std::make_shared<RecordingObserver>();
  // 第二个观测器实例
  std::shared_ptr<RecordingObserver> obs2 =
      std::make_shared<RecordingObserver>();

  // 状态 A 超时配置
  StateConfig cfg_a;
  cfg_a.timeout = std::chrono::milliseconds(100);

  // 状态机配置选项
  StateMachineOptions opts;
  opts.clock = clock;

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder.addLambdaState("A", [](LambdaState&) {}, builtin::kRootStateId, cfg_a)
      .addLambdaState("B", [](LambdaState&) {})
      .addLambdaState("C", [](LambdaState&) {})
      .setInitialState("A")
      .onTimeout("A", "B")
      .addTransition("B", "ev.guarded", "C",
                     [](const StateContext&, const Event&) { return false; })
      .addObserver(obs1)
      .addObserver(obs2);

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  clock->advance(std::chrono::milliseconds(100));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.guarded"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  ASSERT_EQ(sm->switchTask("C", PreemptPolicy::Graceful, nullptr, "sw"),
            ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->stop(), ErrorCode::Ok);

  EXPECT_EQ(obs1->enters, obs2->enters);
  EXPECT_EQ(obs1->exits, obs2->exits);
  EXPECT_EQ(obs1->transitions.size(), 2u);
  EXPECT_EQ(obs2->transitions.size(), 2u);
  EXPECT_EQ(obs1->rejected.size(), 1u);
  EXPECT_EQ(obs2->rejected.size(), 1u);
  EXPECT_EQ(obs1->preempts.size(), 1u);
  EXPECT_EQ(obs2->preempts.size(), 1u);
  EXPECT_EQ(obs1->timeouts.size(), 1u);
  EXPECT_EQ(obs2->timeouts.size(), 1u);
}

// 验证 ITransitionInterceptor 放行与拦截机制（用例 T1-F09-03）
TEST(Tier1_F09_BuilderHooksVisualizers, T1_F09_03_TransitionInterceptor) {
  // 观测器实例
  std::shared_ptr<RecordingObserver> obs =
      std::make_shared<RecordingObserver>();
  // 拦截器实例
  std::shared_ptr<ConfigurableInterceptor> icp =
      std::make_shared<ConfigurableInterceptor>(
          [](const TransitionRule&, const StateContext&, const Event& ev) {
            if (ev.id == "ev.deny") {
              return InterceptDecision(false, "safety_lock");
            }
            return InterceptDecision(true);
          });

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A")
      .addTransition("A", "ev.deny", "B")
      .addTransition("A", "ev.allow", "B")
      .addObserver(obs)
      .addInterceptor(icp);

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_EQ(sm->postEvent("ev.deny"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "A");
  ASSERT_EQ(obs->rejected.size(), 1u);
  EXPECT_EQ(obs->rejected[0].reason, "safety_lock");

  ASSERT_EQ(sm->postEvent("ev.allow"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "B");
}

// 验证 TaskRegistry 注册泛型类型与自定义工厂实例化状态（用例 T1-F09-04）
TEST(Tier1_F09_BuilderHooksVisualizers, T1_F09_04_TaskRegistryAndFactory) {
  // 自定义状态工厂类
  class CustomFactory : public IStateFactory {
   public:
    // 根据标识与初始化参数创建状态实例
    std::shared_ptr<IState> create(const StateId& id,
                                   const Blackboard& init_params) override {
      return std::make_shared<ParamTaskState>(id, init_params);
    }
  };

  // 任务类型注册表实例
  TaskRegistry registry;
  registry.registerStateType<ParamTaskState>("t1");
  registry.registerFactory("t2", std::make_shared<CustomFactory>());

  // 初始化参数黑板
  std::shared_ptr<Blackboard> params = Blackboard::createRoot();
  params->set<double>("target_speed", 2.5);
  params->set<std::string>("mode", "auto");

  // 通过泛型模板创建的第一个状态
  std::shared_ptr<IState> s1 = registry.instantiate("t1", "node1", *params);
  // 通过自定义工厂创建的第二个状态
  std::shared_ptr<IState> s2 = registry.instantiate("t2", "node2", *params);
  ASSERT_NE(s1, nullptr);
  ASSERT_NE(s2, nullptr);
  EXPECT_EQ(s1->id(), "node1");
  EXPECT_EQ(s2->id(), "node2");
  EXPECT_EQ(std::dynamic_pointer_cast<ParamTaskState>(s1)->target_speed, 2.5);
  EXPECT_EQ(std::dynamic_pointer_cast<ParamTaskState>(s2)->mode, "auto");
}

// 验证 MermaidExporter 与 DotExporter 导出有效拓扑文本（用例 T1-F09-05）
TEST(Tier1_F09_BuilderHooksVisualizers, T1_F09_05_MermaidAndDotExporters) {
  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("run", [](LambdaState&) {})
      .setInitialState("idle")
      .addTransition("idle", "ev.start", "run");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 导出的 Mermaid 状态图文本
  const std::string mermaid = sm->exportGraph(MermaidExporter());
  // 导出的 Graphviz DOT 状态图文本
  const std::string dot_txt = sm->exportGraph(DotExporter());

  EXPECT_NE(mermaid.find("stateDiagram-v2"), std::string::npos);
  EXPECT_NE(mermaid.find("idle"), std::string::npos);
  EXPECT_NE(mermaid.find("run"), std::string::npos);
  EXPECT_NE(dot_txt.find("digraph"), std::string::npos);
  EXPECT_NE(dot_txt.find("idle"), std::string::npos);
  EXPECT_NE(dot_txt.find("run"), std::string::npos);

  if (std::system("command -v dot >/dev/null 2>&1") == 0) {
    // 临时 DOT 文件路径
    const std::string dot_path = "/tmp/easy_sm_e2e_t1_f09_05.dot";
    {
      // 文件输出流
      std::ofstream ofs(dot_path.c_str());
      ofs << dot_txt;
    }
    // 调用 dot 命令校验语法
    const std::string cmd = "dot -Tsvg " + dot_path + " -o /dev/null";
    EXPECT_EQ(std::system(cmd.c_str()), 0);
    std::remove(dot_path.c_str());
  }
}

}  // 结束匿名命名空间
