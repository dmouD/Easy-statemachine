#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>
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

namespace {

using namespace easy_sm::core;
using namespace easy_sm_e2e;

// 验证 External 自转移触发退出再重入、取消旧令牌并递增世代号（用例 T2-F06-01）
TEST(Tier2_F06_HsmEngine, T2_F06_01_ExternalSelfTransition) {
  // 顺序日志向量
  std::vector<std::string> seq;
  // 记录历史令牌与世代号列表
  std::vector<CancelToken> tokens;
  // 记录世代号列表
  std::vector<ExecutionEpoch> epochs;

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addLambdaState("A",
                      [&](LambdaState& s) {
                        s.onEnter([&](StateContext& ctx) {
                          seq.push_back("enter");
                          tokens.push_back(ctx.cancelToken());
                          epochs.push_back(ctx.epoch());
                        });
                        s.onExit([&](StateContext&) { seq.push_back("exit"); });
                      })
      .setInitialState("A")
      .addTransition(TransitionRule("A", "ev.self", "A", TransitionKind::External));

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.self"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);

  EXPECT_EQ(seq, (std::vector<std::string>{"enter", "exit", "enter"}));
  ASSERT_EQ(tokens.size(), 2u);
  EXPECT_TRUE(tokens[0].isCancelled());
  EXPECT_FALSE(tokens[1].isCancelled());
  EXPECT_GT(epochs[1], epochs[0]);
}

// 验证首次进入多层 Deep 复合状态且无历史记录时沿 initialChild 展开（用例 T2-F06-02）
TEST(Tier2_F06_HsmEngine, T2_F06_02_DeepHistoryFirstEntry) {
  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addCompositeState("L1", "L1/L2", HistoryMode::Deep)
      .addCompositeState("L1/L2", "L1/L2/L3", HistoryMode::Deep, "L1")
      .addCompositeState("L1/L2/L3", "L1/L2/L3/leaf", HistoryMode::Deep, "L1/L2")
      .addLambdaState("L1/L2/L3/leaf", [](LambdaState&) {}, "L1/L2/L3")
      .setInitialState("L1");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "L1/L2/L3/leaf");
  EXPECT_EQ(
      sm->activeStatePath(),
      (std::vector<StateId>{"root", "L1", "L1/L2", "L1/L2/L3", "L1/L2/L3/leaf"}));
}

// 验证同源同事件多条规则按优先级匹配守卫并在全假时拒绝（用例 T2-F06-03）
TEST(Tier2_F06_HsmEngine, T2_F06_03_RulePriorityTieBreakAndAllFalse) {
  // 控制守卫放行开关
  bool allow_mid = true;
  // 观测器实例
  std::shared_ptr<RecordingObserver> obs =
      std::make_shared<RecordingObserver>();

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B", [](LambdaState&) {})
      .addLambdaState("C", [](LambdaState&) {})
      .setInitialState("A")
      .addTransition(TransitionRule(
          "A", "ev", "C", TransitionKind::External,
          [](const StateContext&, const Event&) { return false; }, nullptr, 10))
      .addTransition(TransitionRule(
          "A", "ev", "B", TransitionKind::External,
          [&allow_mid](const StateContext&, const Event&) { return allow_mid; },
          nullptr, 5))
      .addTransition(TransitionRule(
          "A", "ev", "C", TransitionKind::External,
          [&allow_mid](const StateContext&, const Event&) { return allow_mid; },
          nullptr, 1))
      .addTransition("B", "ev.back", "A")
      .addObserver(obs);

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_EQ(sm->postEvent("ev"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "B");

  ASSERT_EQ(sm->postEvent("ev.back"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  allow_mid = false;
  ASSERT_EQ(sm->postEvent("ev"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "A");
  EXPECT_GE(obs->rejected.size(), 1u);
}

// 验证深层活跃链上投递未处理事件时平稳忽略不崩溃（用例 T2-F06-04）
TEST(Tier2_F06_HsmEngine, T2_F06_04_UnhandledEventBubbling) {
  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addCompositeState("op", "op/sub")
      .addCompositeState("op/sub", "op/sub/leaf", HistoryMode::None, "op")
      .addLambdaState("op/sub/leaf", [](LambdaState&) {}, "op/sub")
      .setInitialState("op");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.unknown"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "op/sub/leaf");
}

// 验证 LCA 退出多层子状态时自底向上取消令牌与隔离局部黑板（用例 T2-F06-05）
TEST(Tier2_F06_HsmEngine, T2_F06_05_LcaExitTeardownOrder) {
  // 记录取消回调触发顺序的向量
  std::vector<std::string> cancel_order;
  // 状态 B 中检测旧局部黑板键是否存在
  bool b_saw_old_local = true;

  // 自定义带局部键与取消顺序记录的复合状态
  class ScopeComposite : public CompositeState {
   public:
    // 构造函数传入标识、初始子状态与取消顺序列表引用
    ScopeComposite(StateId id,
                   StateId init_c,
                   std::vector<std::string>& order_ref)
        : CompositeState(std::move(id), std::move(init_c)),
          order_ref_(order_ref) {}
    // 进入状态时写入局部黑板并注册取消回调
    void onEnter(StateContext& ctx) override {
      ctx.localBlackboard().set<int>("k_" + id(), 1);
      const StateId cap_id = id();
      ctx.cancelToken().onCancel(
          [this, cap_id]() { order_ref_.push_back(cap_id); });
    }

   private:
    // 外部记录取消顺序的向量引用
    std::vector<std::string>& order_ref_;
  };

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<ScopeComposite>("A", "A/A1", cancel_order))
      .addState(
          std::make_shared<ScopeComposite>("A/A1", "A/A1/A1a", cancel_order),
          "A")
      .addLambdaState("A/A1/A1a",
                      [&cancel_order](LambdaState& s) {
                        s.onEnter([&cancel_order](StateContext& ctx) {
                          ctx.localBlackboard().set<int>("k_leaf", 9);
                          ctx.cancelToken().onCancel([&cancel_order]() {
                            cancel_order.push_back("A/A1/A1a");
                          });
                        });
                      },
                      "A/A1")
      .addLambdaState("B",
                      [&b_saw_old_local](LambdaState& s) {
                        s.onEnter([&b_saw_old_local](StateContext& ctx) {
                          b_saw_old_local = ctx.localBlackboard().has("k_leaf") ||
                                            ctx.localBlackboard().has("k_A") ||
                                            ctx.localBlackboard().has("k_A/A1");
                        });
                      })
      .setInitialState("A")
      .addTransition("A", "ev.exit_all", "B");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.exit_all"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);

  EXPECT_EQ(cancel_order,
            (std::vector<std::string>{"A/A1/A1a", "A/A1", "A"}));
  EXPECT_FALSE(b_saw_old_local);
}

// 验证有界队列满队返回 QueueFull 且 Critical 事件挤掉最低优先级事件（用例 T2-F07-01）
TEST(Tier2_F07_QueueRtcSwitch, T2_F07_01_BoundedQueueCapacityAndCriticalEviction) {
  // 状态机配置选项，队列容量设为 3
  StateMachineOptions opts;
  opts.max_event_queue_size = 3;

  // 记录出队事件处理顺序的向量
  std::vector<std::string> order;
  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder.addLambdaState("S", [](LambdaState&) {}).setInitialState("S");

  for (const char* name : {"n1", "n2", "n3", "n4", "c1"}) {
    std::string ev(name);
    builder.addTransition(TransitionRule(
        "S", ev, "", TransitionKind::Internal, nullptr,
        [&order, ev](StateContext&, const Event&) { order.push_back(ev); }));
  }

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  EXPECT_EQ(sm->postEvent("n1", EventPriority::Normal), ErrorCode::Ok);
  EXPECT_EQ(sm->postEvent("n2", EventPriority::Normal), ErrorCode::Ok);
  EXPECT_EQ(sm->postEvent("n3", EventPriority::Normal), ErrorCode::Ok);
  EXPECT_EQ(sm->postEvent("n4", EventPriority::Normal), ErrorCode::QueueFull);
  EXPECT_EQ(sm->postEvent("c1", EventPriority::Critical), ErrorCode::Ok);

  EXPECT_EQ(sm->processEvents(10), 3u);
  EXPECT_EQ(order, (std::vector<std::string>{"c1", "n2", "n3"}));
}

// 验证状态回调内重入 postEvent 不发生递归嵌套，严格遵循 RTC（用例 T2-F07-02）
TEST(Tier2_F07_QueueRtcSwitch, T2_F07_02_ReentrantPostEventRtc) {
  // 在 onEnter(A) 投递后立即观察到的当前叶子状态
  StateId leaf_inside_enter;
  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addLambdaState("A",
                      [&](LambdaState& s) {
                        s.onEnter([&](StateContext& ctx) {
                          ctx.postEvent("ev.to_b");
                          leaf_inside_enter = ctx.stateId();
                        });
                      })
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A")
      .addTransition("A", "ev.to_b", "B");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(leaf_inside_enter, "A");
  EXPECT_EQ(sm->currentLeafState(), "A");
  EXPECT_GE(sm->processEvents(10), 1u);
  EXPECT_EQ(sm->currentLeafState(), "B");
}

// 验证 StateConfig::timeout 零值/负值不触发以及 T-1/T 精确边界（用例 T2-F07-03）
TEST(Tier2_F07_QueueRtcSwitch, T2_F07_03_TimeoutZeroNegativeAndBoundary) {
  // 模拟时钟实例
  std::shared_ptr<MockClock> clock = std::make_shared<MockClock>();
  // 状态机配置选项
  StateMachineOptions opts;
  opts.clock = clock;

  // 零超时配置
  StateConfig zero_cfg;
  zero_cfg.timeout = Duration::zero();
  // 负超时配置
  StateConfig neg_cfg;
  neg_cfg.timeout = std::chrono::milliseconds(-10);
  // 500 毫秒超时配置
  StateConfig exact_cfg;
  exact_cfg.timeout = std::chrono::milliseconds(500);

  // 负超时单独校验：允许构建期拒绝或运行时永不超时
  {
    StateMachineBuilder neg_builder(opts);
    neg_builder
        .addLambdaState("N", [](LambdaState&) {}, builtin::kRootStateId, neg_cfg)
        .addLambdaState("B", [](LambdaState&) {})
        .setInitialState("N")
        .onTimeout("N", "B");
    std::unique_ptr<StateMachine> neg_sm = neg_builder.build();
    if (neg_sm != nullptr) {
      ASSERT_EQ(neg_sm->start(), ErrorCode::Ok);
      clock->advance(std::chrono::seconds(1000));
      EXPECT_EQ(neg_sm->tick(), ErrorCode::Ok);
      EXPECT_EQ(neg_sm->currentLeafState(), "N");
    }
  }

  // 状态机构建器实例（验证 0ms 不超时以及 499ms/500ms 边界）
  StateMachineBuilder builder(opts);
  builder
      .addLambdaState("Z", [](LambdaState&) {}, builtin::kRootStateId, zero_cfg)
      .addLambdaState("A", [](LambdaState&) {}, builtin::kRootStateId, exact_cfg)
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("Z")
      .onTimeout("Z", "B")
      .onTimeout("A", "B")
      .addTransition("Z", "ev.to_a", "A");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  clock->advance(std::chrono::seconds(1000));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "Z");

  ASSERT_EQ(sm->postEvent("ev.to_a"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  clock->advance(std::chrono::milliseconds(499));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "A");

  clock->advance(std::chrono::milliseconds(1));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "B");
}

// 验证未启动、重复启动、未知目标与禁用直接切任务的错误返回（用例 T2-F07-04）
TEST(Tier2_F07_QueueRtcSwitch, T2_F07_04_InvalidLifecycleAndDirectSwitchOff) {
  // 禁用直接切任务的状态机选项
  StateMachineOptions opts;
  opts.allow_direct_task_switch = false;

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder.addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);

  EXPECT_EQ(sm->tick(), ErrorCode::NotStarted);
  EXPECT_EQ(sm->postEvent("ev"), ErrorCode::NotStarted);
  EXPECT_EQ(sm->switchTask("B"), ErrorCode::NotStarted);

  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(sm->start(), ErrorCode::AlreadyStarted);

  // 查询未知目标的异步切换回执
  std::future<ErrorCode> unknown_fut = sm->switchTaskAsync("unknown");
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_NE(unknown_fut.get(), ErrorCode::Ok);

  // 禁用直切时的异步切换回执
  std::future<ErrorCode> disabled_fut = sm->switchTaskAsync("B");
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_NE(disabled_fut.get(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "A");
}

// 验证 processEvents(0) 边界与多生产者并发投递稳定性（用例 T2-F07-05）
TEST(Tier2_F07_QueueRtcSwitch, T2_F07_05_ZeroBudgetAndMultiProducerStress) {
  // 记录紧急事件消费次数的原子计数器
  std::atomic<int> critical_handled{0};
  // 状态机配置选项
  StateMachineOptions opts;
  opts.max_event_queue_size = 512;

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder.addLambdaState("S", [](LambdaState&) {})
      .setInitialState("S")
      .addTransition(TransitionRule(
          "S", "ev.crit", "", TransitionKind::Internal, nullptr,
          [&critical_handled](StateContext&, const Event&) {
            critical_handled.fetch_add(1);
          }))
      .addTransition(TransitionRule("S", "ev.norm", "", TransitionKind::Internal));

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_EQ(sm->postEvent("ev.norm"), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.norm"), ErrorCode::Ok);
  EXPECT_EQ(sm->processEvents(0), 0u);
  EXPECT_EQ(sm->processEvents(10), 2u);

  // 生产者线程列表
  std::vector<std::thread> producers;
  for (int p = 0; p < 4; ++p) {
    producers.emplace_back([&sm, p]() {
      for (int i = 0; i < 120; ++i) {
        (void)sm->postEvent("ev.norm", EventPriority::Normal);
      }
      if (p == 0) {
        for (int c = 0; c < 10; ++c) {
          EXPECT_EQ(sm->postEvent("ev.crit", EventPriority::Critical),
                    ErrorCode::Ok);
        }
      }
    });
  }

  for (int t = 0; t < 200; ++t) {
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
  for (std::size_t i = 0; i < producers.size(); ++i) {
    producers[i].join();
  }
  while (sm->processEvents(64) > 0u) {
  }
  EXPECT_EQ(critical_handled.load(), 10);
}

// 验证异步抢占超时 preempt_timeout 在 T-1ms 与 T 时刻精确边界（用例 T2-F08-01）
TEST(Tier2_F08_Preemption, T2_F08_01_PreemptTimeoutBoundary) {
  // 模拟时钟实例
  std::shared_ptr<MockClock> clock = std::make_shared<MockClock>();
  // 观测器实例
  std::shared_ptr<RecordingObserver> obs =
      std::make_shared<RecordingObserver>();

  // 永不主动结束清理的测试状态
  std::shared_ptr<AsyncPreemptTestState> stuck_a =
      std::make_shared<AsyncPreemptTestState>("A", 999999, false, true);
  // 配置 200 毫秒抢占超时
  StateConfig cfg_a;
  cfg_a.preempt_timeout = std::chrono::milliseconds(200);

  // 状态机配置选项
  StateMachineOptions opts;
  opts.clock = clock;

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder.addState(stuck_a, builtin::kRootStateId, cfg_a)
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A")
      .addObserver(obs);

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->switchTask("B", PreemptPolicy::Graceful), ErrorCode::Ok);

  // t=0ms 发起异步抢占微阶段
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_TRUE(sm->isPreempting());
  EXPECT_EQ(sm->currentLeafState(), "A");

  // t=199ms 仍处于清理等待中
  clock->advance(std::chrono::milliseconds(199));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_TRUE(sm->isPreempting());
  EXPECT_EQ(sm->currentLeafState(), "A");

  // t=200ms 达到抢占超时上限并强切至 B
  clock->advance(std::chrono::milliseconds(1));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_FALSE(sm->isPreempting());
  EXPECT_EQ(sm->currentLeafState(), "B");
  EXPECT_GE(obs->timeouts.size(), 1u);
}

// 验证 preempt_timeout 为 0ms 或负值时不会永久卡在 PendingPreempt（用例 T2-F08-02）
TEST(Tier2_F08_Preemption, T2_F08_02_ZeroOrNegativePreemptTimeout) {
  // 模拟时钟实例
  std::shared_ptr<MockClock> clock = std::make_shared<MockClock>();
  // 状态机配置选项
  StateMachineOptions opts;
  opts.clock = clock;

  // 零抢占超时配置
  StateConfig cfg_zero;
  cfg_zero.preempt_timeout = Duration::zero();
  // 负抢占超时配置
  StateConfig cfg_neg;
  cfg_neg.preempt_timeout = std::chrono::milliseconds(-5);

  // 负抢占超时单独校验：允许构建期拒绝或立即脱离清理阶段
  {
    StateMachineBuilder neg_builder(opts);
    neg_builder
        .addState(std::make_shared<AsyncPreemptTestState>("B", 9999, false, true),
                  builtin::kRootStateId, cfg_neg)
        .addLambdaState("C", [](LambdaState&) {})
        .setInitialState("B");
    std::unique_ptr<StateMachine> neg_sm = neg_builder.build();
    if (neg_sm != nullptr) {
      ASSERT_EQ(neg_sm->start(), ErrorCode::Ok);
      ASSERT_EQ(neg_sm->switchTask("C", PreemptPolicy::Graceful), ErrorCode::Ok);
      EXPECT_EQ(neg_sm->tick(), ErrorCode::Ok);
      clock->advance(std::chrono::milliseconds(1));
      EXPECT_EQ(neg_sm->tick(), ErrorCode::Ok);
      EXPECT_EQ(neg_sm->currentLeafState(), "C");
    }
  }

  // 状态机构建器实例（验证 0ms 抢占超时）
  StateMachineBuilder builder(opts);
  builder
      .addState(std::make_shared<AsyncPreemptTestState>("A", 9999, false, true),
                builtin::kRootStateId, cfg_zero)
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_EQ(sm->switchTask("B", PreemptPolicy::Graceful), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  clock->advance(std::chrono::milliseconds(1));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "B");
}

// 验证 PendingPreempt 清理期间收到 Critical 急停事件立即强切（用例 T2-F08-03）
TEST(Tier2_F08_Preemption, T2_F08_03_CriticalEstopOverridesPendingPreempt) {
  // 需要 10 步清理的状态 A
  std::shared_ptr<AsyncPreemptTestState> state_a =
      std::make_shared<AsyncPreemptTestState>("A", 10, false, true);

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addState(state_a)
      .addLambdaState("B", [](LambdaState&) {})
      .addLambdaState("estop", [](LambdaState&) {})
      .setInitialState("A")
      .addGlobalTransition("ev.estop", "estop");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 发起优雅切换至 B 进入 PendingPreempt
  std::future<ErrorCode> fut_b = sm->switchTaskAsync("B", PreemptPolicy::Graceful);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_TRUE(sm->isPreempting());

  // 清理中途投递 Critical 急停事件
  ASSERT_EQ(sm->postEvent("ev.estop", EventPriority::Critical), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);

  EXPECT_FALSE(sm->isPreempting());
  EXPECT_EQ(sm->currentLeafState(), "estop");
  EXPECT_NE(fut_b.get(), ErrorCode::Ok);
}

// 验证 onPreemptUpdate 返回 Failed 时能够退出清理阶段而不死循环（用例 T2-F08-04）
TEST(Tier2_F08_Preemption, T2_F08_04_PreemptCleanupFailedExitsCleanly) {
  // 清理即返回 Failed 的状态 A
  std::shared_ptr<AsyncPreemptTestState> state_a =
      std::make_shared<AsyncPreemptTestState>("A", 5, true, true);
  // 观测器实例
  std::shared_ptr<RecordingObserver> obs =
      std::make_shared<RecordingObserver>();

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addState(state_a)
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A")
      .addObserver(obs);

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 异步切换回执
  std::future<ErrorCode> fut = sm->switchTaskAsync("B", PreemptPolicy::Graceful);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_FALSE(sm->isPreempting());
  EXPECT_EQ(state_a->exit_count, 1);
  // 清理失败后应通知错误或完成退出而不卡在 PendingPreempt
  (void)fut.get();
}

// 验证 PendingPreempt 期间再次提交 switchTask 的行为（用例 T2-F08-05）
TEST(Tier2_F08_Preemption, T2_F08_05_OverlappingSwitchTaskWhilePreempting) {
  // 需要 3 步清理的状态 A
  std::shared_ptr<AsyncPreemptTestState> state_a =
      std::make_shared<AsyncPreemptTestState>("A", 3, false, true);

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addState(state_a)
      .addLambdaState("B", [](LambdaState&) {})
      .addLambdaState("C", [](LambdaState&) {})
      .setInitialState("A");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 第一次切换进入 PendingPreempt
  std::future<ErrorCode> fut_b = sm->switchTaskAsync("B", PreemptPolicy::Graceful);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_TRUE(sm->isPreempting());

  // PendingPreempt 期间提交 RejectIfBusy 应确定性拒绝
  std::future<ErrorCode> fut_c_reject =
      sm->switchTaskAsync("C", PreemptPolicy::RejectIfBusy);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(fut_c_reject.get(), ErrorCode::PreemptRejected);

  // 再提交一次 Graceful 应正常结算不悬空或崩溃
  std::future<ErrorCode> fut_c_grace =
      sm->switchTaskAsync("C", PreemptPolicy::Graceful);
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  }
  (void)fut_b.get();
  EXPECT_EQ(fut_c_grace.get(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "C");
}

// 验证 Builder::validate 检出无初始状态、未知目标、重复状态、空标识等异常（用例 T2-F09-01）
TEST(Tier2_F09_BuilderHooksVisualizers, T2_F09_01_BuilderInvalidTopologies) {
  // 校验失败辅助判断函数
  auto expect_invalid = [](const StateMachineBuilder& b) {
    std::string err;
    const ErrorCode code = b.validate(&err);
    EXPECT_NE(code, ErrorCode::Ok);
    EXPECT_FALSE(err.empty());
  };

  // 无初始状态
  {
    StateMachineBuilder b;
    b.addLambdaState("A", [](LambdaState&) {});
    expect_invalid(b);
  }
  // 未知初始状态
  {
    StateMachineBuilder b;
    b.addLambdaState("A", [](LambdaState&) {}).setInitialState("missing");
    expect_invalid(b);
  }
  // 重复状态标识
  {
    StateMachineBuilder b;
    b.addLambdaState("A", [](LambdaState&) {})
        .addLambdaState("A", [](LambdaState&) {})
        .setInitialState("A");
    expect_invalid(b);
  }
  // 未知父状态
  {
    StateMachineBuilder b;
    b.addLambdaState("A", [](LambdaState&) {}, "ghost_parent")
        .setInitialState("A");
    expect_invalid(b);
  }
  // 转移目标状态不存在
  {
    StateMachineBuilder b;
    b.addLambdaState("A", [](LambdaState&) {})
        .setInitialState("A")
        .addTransition("A", "ev", "missing_target");
    expect_invalid(b);
  }
  // 空状态标识
  {
    StateMachineBuilder b;
    b.addLambdaState("", [](LambdaState&) {}).setInitialState("");
    expect_invalid(b);
  }
}

// 验证 Builder::validate 检出父子环路及错误 initial_child（用例 T2-F09-02）
TEST(Tier2_F09_BuilderHooksVisualizers, T2_F09_02_HierarchyCycleAndBadInitialChild) {
  // 父子环路拓扑
  {
    StateMachineBuilder b;
    b.addCompositeState("A", "B", HistoryMode::None, "B")
        .addCompositeState("B", "A", HistoryMode::None, "A")
        .setInitialState("A");
    std::string err;
    EXPECT_EQ(b.validate(&err), ErrorCode::InvalidHierarchy);
    EXPECT_EQ(b.build(), nullptr);
  }
  // initial_child 非该复合状态直接子状态
  {
    StateMachineBuilder b;
    b.addCompositeState("p", "other")
        .addLambdaState("p/c", [](LambdaState&) {}, "p")
        .addLambdaState("other", [](LambdaState&) {})
        .setInitialState("p");
    std::string err;
    EXPECT_EQ(b.validate(&err), ErrorCode::InvalidHierarchy);
    EXPECT_EQ(b.build(), nullptr);
  }
}

// 验证 Internal 与 External 转移对空目标状态的不同校验结果（用例 T2-F09-03）
TEST(Tier2_F09_BuilderHooksVisualizers, T2_F09_03_EmptyTargetInternalVsExternal) {
  // 内部转移允许空目标状态
  {
    StateMachineBuilder b;
    b.addLambdaState("A", [](LambdaState&) {})
        .setInitialState("A")
        .addTransition(TransitionRule("A", "e", "", TransitionKind::Internal));
    std::string err;
    EXPECT_EQ(b.validate(&err), ErrorCode::Ok);
  }
  // 外部转移不允许空目标状态
  {
    StateMachineBuilder b;
    b.addLambdaState("A", [](LambdaState&) {})
        .setInitialState("A")
        .addTransition(TransitionRule("A", "e", "", TransitionKind::External));
    std::string err;
    EXPECT_NE(b.validate(&err), ErrorCode::Ok);
  }
}

// 验证向 Builder 与 StateMachine 传入空指针依赖不会崩溃（用例 T2-F09-04）
TEST(Tier2_F09_BuilderHooksVisualizers, T2_F09_04_NullDependencyHandling) {
  // 配置空时钟与空日志器的选项
  StateMachineOptions opts;
  opts.clock = nullptr;
  opts.logger = nullptr;

  // 空状态指针应被安全拒绝或忽略而不崩溃
  {
    StateMachineBuilder null_state_builder(opts);
    null_state_builder.addState(nullptr)
        .addLambdaState("A", [](LambdaState&) {})
        .setInitialState("A");
    std::string err;
    if (null_state_builder.validate(&err) != ErrorCode::Ok) {
      EXPECT_EQ(null_state_builder.build(), nullptr);
    }
  }

  // 配置空观测器、空拦截器与空时钟/日志器应回退默认实现并正常运行
  StateMachineBuilder builder(opts);
  builder.addLambdaState("A", [](LambdaState&) {})
      .setInitialState("A")
      .addObserver(nullptr)
      .addInterceptor(nullptr);

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  sm->addObserver(nullptr);
  sm->addInterceptor(nullptr);
  EXPECT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
}

// 验证 TaskRegistry 未知类型返回空指针与 IConfigLoader 失败错误码（用例 T2-F09-05）
TEST(Tier2_F09_BuilderHooksVisualizers, T2_F09_05_UnknownTypeAndLoaderError) {
  // 任务注册表实例
  TaskRegistry registry;
  // 根参数黑板
  std::shared_ptr<Blackboard> bb = Blackboard::createRoot();
  EXPECT_EQ(registry.instantiate("nonexistent", "id", *bb), nullptr);

  // 自定义文本配置加载器实例
  SimpleTextConfigLoader loader;
  // 状态机构建器实例
  StateMachineBuilder builder;
  EXPECT_NE(loader.loadInto("/nonexistent/easy_sm_missing.conf", registry,
                            builder),
            ErrorCode::Ok);
}

}  // 结束匿名命名空间
