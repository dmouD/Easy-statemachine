#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "core_e2e_fixtures.hpp"
#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/cancel_token.hpp"
#include "easy_sm/core/clock.hpp"
#include "easy_sm/core/event.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/logger.hpp"
#include "easy_sm/core/state_machine.hpp"
#include "easy_sm/core/transition.hpp"
#include "easy_sm/core/types.hpp"

namespace {

using namespace easy_sm::core;
using namespace easy_sm_e2e;

// 验证 MockClock 零时长推进保持精确相等（用例 T2-F02-01）
TEST(Tier2_F02_TypesClockLogger, T2_F02_01_MockClockZeroAdvance) {
  // 模拟时钟实例
  MockClock clock;
  // 初始时间基准点
  const TimePoint t0 = clock.now();
  clock.advance(Duration::zero());
  EXPECT_EQ(clock.now(), t0);
}

// 验证 MockClock 负间隔推进不会崩溃或发生未定义溢出（用例 T2-F02-02）
TEST(Tier2_F02_TypesClockLogger, T2_F02_02_MockClockNegativeAdvance) {
  // 模拟时钟实例
  MockClock clock(TimePoint(std::chrono::seconds(10)));
  // 初始时间点
  const TimePoint t0 = clock.now();
  EXPECT_NO_THROW(clock.advance(std::chrono::milliseconds(-50)));
  // 负推进后的时间点（可能钳位或回退，均应确定且小于等于初始时间）
  const TimePoint t1 = clock.now();
  EXPECT_LE(t1, t0);
}

// 验证 MockClock 多线程并发读写无竞态与崩溃（用例 T2-F02-03）
TEST(Tier2_F02_TypesClockLogger, T2_F02_03_MockClockConcurrentReadWrite) {
  // 模拟时钟实例
  MockClock clock;
  // 停止标志位
  std::atomic<bool> stop{false};
  // 读线程列表
  std::vector<std::thread> readers;

  for (int i = 0; i < 4; ++i) {
    readers.emplace_back([&clock, &stop]() {
      TimePoint prev = clock.now();
      while (!stop.load()) {
        const TimePoint cur = clock.now();
        EXPECT_GE(cur, prev);
        prev = cur;
      }
    });
  }

  for (int step = 0; step < 1000; ++step) {
    clock.advance(std::chrono::microseconds(100));
  }
  stop.store(true);
  for (std::size_t i = 0; i < readers.size(); ++i) {
    readers[i].join();
  }
}

// 验证 ConsoleLogger 处理空字符串、超长字符串、格式符与中文（用例 T2-F02-04）
TEST(Tier2_F02_TypesClockLogger, T2_F02_04_ConsoleLoggerEdgeStrings) {
  // 控制台日志器实例
  ConsoleLogger logger(LogLevel::Debug);
  // 超长填充字符串
  const std::string big_str(4096, 'x');
  testing::internal::CaptureStdout();
  testing::internal::CaptureStderr();
  EXPECT_NO_THROW({
    logger.info("");
    logger.info(big_str);
    logger.warn("%s%n%x");
    logger.error("状态切换成功\n");
  });
  (void)testing::internal::GetCapturedStdout();
  (void)testing::internal::GetCapturedStderr();
}

// 验证 ConsoleLogger 日志级别过滤边界行为（用例 T2-F02-05）
TEST(Tier2_F02_TypesClockLogger, T2_F02_05_ConsoleLoggerLevelFilter) {
  // 控制台日志器实例，初始设为 Error 级别
  ConsoleLogger logger(LogLevel::Error);
  testing::internal::CaptureStdout();
  testing::internal::CaptureStderr();
  logger.debug("msg_debug");
  logger.info("msg_info");
  logger.warn("msg_warn");
  logger.error("msg_error");
  // 捕获到的合并输出
  const std::string combined = testing::internal::GetCapturedStdout() +
                               testing::internal::GetCapturedStderr();
  EXPECT_EQ(combined.find("msg_debug"), std::string::npos);
  EXPECT_EQ(combined.find("msg_info"), std::string::npos);
  EXPECT_EQ(combined.find("msg_warn"), std::string::npos);
  EXPECT_NE(combined.find("msg_error"), std::string::npos);
}

// 验证重复调用 CancelSource::cancel 具备严格幂等性（用例 T2-F03-01）
TEST(Tier2_F03_CancelTokenEpoch, T2_F03_01_IdempotentCancel) {
  // 取消源实例
  CancelSource src(5);
  // 回调触发次数
  int cb_count = 0;
  src.token().onCancel([&cb_count]() { ++cb_count; });

  src.cancel();
  src.cancel();
  src.cancel();

  EXPECT_TRUE(src.isCancelled());
  EXPECT_EQ(cb_count, 1);
}

// 验证 CancelToken 生命周期超过 CancelSource 后仍可安全访问（用例 T2-F03-02）
TEST(Tier2_F03_CancelTokenEpoch, T2_F03_02_TokenOutlivesSource) {
  // 外部持有已销毁取消源派生出的令牌
  CancelToken tok;
  {
    // 局部作用域取消源
    CancelSource src(9);
    tok = src.token();
  }
  // 回调触发计数
  int cb_count = 0;
  EXPECT_FALSE(tok.isCancelled());
  EXPECT_EQ(tok.epoch(), 9u);
  tok.onCancel([&cb_count]() { ++cb_count; });
  EXPECT_EQ(cb_count, 0);
}

// 验证多线程并发注册 onCancel 与调用 cancel 无死锁且不遗漏（用例 T2-F03-03）
TEST(Tier2_F03_CancelTokenEpoch, T2_F03_03_ConcurrentOnCancelVsCancel) {
  for (int trial = 0; trial < 50; ++trial) {
    // 当前轮次取消源
    CancelSource src(static_cast<ExecutionEpoch>(trial + 1));
    // 派生的取消令牌
    CancelToken tok = src.token();
    // 回调触发总次数
    std::atomic<int> total_runs{0};
    // 线程启动同步信号
    std::atomic<bool> go{false};
    // 工作线程集合
    std::vector<std::thread> workers;

    for (int t = 0; t < 4; ++t) {
      workers.emplace_back([tok, &total_runs, &go]() {
        while (!go.load()) {
        }
        for (int k = 0; k < 5; ++k) {
          tok.onCancel([&total_runs]() { total_runs.fetch_add(1); });
        }
      });
    }
    workers.emplace_back([&src, &go]() {
      while (!go.load()) {
      }
      src.cancel();
    });

    go.store(true);
    for (std::size_t i = 0; i < workers.size(); ++i) {
      workers[i].join();
    }
    EXPECT_EQ(total_runs.load(), 20);
  }
}

// 验证过期世代在 postEventIfCurrent 入队时即被拦截丢弃（用例 T2-F03-04）
TEST(Tier2_F03_CancelTokenEpoch, T2_F03_04_StaleEpochAtEnqueue) {
  // 状态 A 执行世代号
  ExecutionEpoch e1 = 0;
  // 状态 B 执行世代号
  ExecutionEpoch e2 = 0;
  // 在状态 B 中使用过期世代 e1 投递的返回值
  bool stale_accepted = true;
  // 状态 C 被错误进入标志
  bool entered_c = false;

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addLambdaState("A",
                      [&e1](LambdaState& s) {
                        s.onEnter([&e1](StateContext& ctx) { e1 = ctx.epoch(); });
                      })
      .addLambdaState(
          "B",
          [&](LambdaState& s) {
            s.onEnter([&](StateContext& ctx) {
              e2 = ctx.epoch();
              stale_accepted =
                  ctx.postEventIfCurrent(e1, Event::make("ev.stale"));
            });
          })
      .addLambdaState("C",
                      [&entered_c](LambdaState& s) {
                        s.onEnter([&entered_c](StateContext&) { entered_c = true; });
                      })
      .setInitialState("A")
      .addTransition("A", "ev.to_b", "B")
      .addTransition("B", "ev.stale", "C");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.to_b"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);

  EXPECT_NE(e1, e2);
  EXPECT_FALSE(stale_accepted);
  EXPECT_FALSE(entered_c);
  EXPECT_EQ(sm->currentLeafState(), "B");
}

// 验证入队后切换状态导致世代过期时出队前二次核验丢弃（用例 T2-F03-05）
TEST(Tier2_F03_CancelTokenEpoch, T2_F03_05_StaleEpochAtDequeueToctou) {
  // 状态 A 执行世代号
  ExecutionEpoch e1 = 0;
  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addLambdaState("A",
                      [&e1](LambdaState& s) {
                        s.onEnter([&e1](StateContext& ctx) { e1 = ctx.epoch(); });
                      })
      .addLambdaState("B", [](LambdaState&) {})
      .addLambdaState("C", [](LambdaState&) {})
      .setInitialState("A")
      .addTransition("B", "ev.x", "C");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 先在 A 活跃时以较低优先级投递绑定 e1 的事件
  EXPECT_TRUE(
      sm->postEventIfCurrent(e1, Event::make("ev.x", EventPriority::Low)));
  // 立即以高优先级强制切换至 B，使 e1 在出队消费 ev.x 前失效
  ASSERT_EQ(sm->switchTask("B", PreemptPolicy::ForceImmediate), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);

  // ev.x 应在出队前因世代不匹配被丢弃，不应触发 B -> C
  EXPECT_EQ(sm->currentLeafState(), "B");
}

// 验证 Blackboard 类型不匹配时的各读取接口契约（用例 T2-F04-01）
TEST(Tier2_F04_Blackboard, T2_F04_01_TypeMismatchAcrossGetters) {
  // 根黑板实例
  std::shared_ptr<Blackboard> bb = Blackboard::createRoot();
  bb->set<int>("k", 42);

  // 输出变量初始化为哨兵值
  double d_out = 1.23;
  EXPECT_FALSE(bb->hasType<double>("k"));
  EXPECT_FALSE(bb->tryGet<double>("k", d_out));
  EXPECT_DOUBLE_EQ(d_out, 1.23);
  EXPECT_DOUBLE_EQ(bb->getOr<double>("k", 9.5), 9.5);
  EXPECT_THROW((void)bb->get<double>("k"), std::runtime_error);
}

// 验证 Blackboard 缺失键与空字符串键的健壮处理（用例 T2-F04-02）
TEST(Tier2_F04_Blackboard, T2_F04_02_MissingAndEmptyKeys) {
  // 根黑板实例
  std::shared_ptr<Blackboard> bb = Blackboard::createRoot();
  EXPECT_THROW((void)bb->get<int>("none"), std::runtime_error);
  EXPECT_FALSE(bb->erase("none"));

  bb->set<int>("", 7);
  // 空键输出变量
  int out = 0;
  EXPECT_TRUE(bb->tryGet<int>("", out));
  EXPECT_EQ(out, 7);
  EXPECT_TRUE(bb->erase(""));
  EXPECT_FALSE(bb->has(""));
}

// 验证 clearLocal 仅清空局部作用域而不影响父黑板（用例 T2-F04-03）
TEST(Tier2_F04_Blackboard, T2_F04_03_ClearLocalPreservesParent) {
  // 根黑板实例
  std::shared_ptr<Blackboard> root = Blackboard::createRoot();
  root->set<int>("g", 1);
  // 子作用域黑板实例
  std::shared_ptr<Blackboard> child = root->createChildScope();
  child->set<int>("g", 2);
  child->set<int>("l", 3);

  child->clearLocal();
  EXPECT_FALSE(child->has("l"));
  EXPECT_EQ(child->get<int>("g"), 1);
  EXPECT_EQ(root->get<int>("g"), 1);
}

// 验证黑板订阅回调内重入读写与无效退订标识安全性（用例 T2-F04-04）
TEST(Tier2_F04_Blackboard, T2_F04_04_ReentrantSubscriptionAndInvalidUnsub) {
  // 根黑板实例
  std::shared_ptr<Blackboard> bb = Blackboard::createRoot();
  // 重入读到的新值
  int read_inside_cb = 0;
  bb->subscribe("a", [&bb, &read_inside_cb](const std::string&) {
    (void)bb->tryGet<int>("a", read_inside_cb);
    bb->set<int>("b", 2);
  });

  bb->set<int>("a", 15);
  EXPECT_EQ(read_inside_cb, 15);
  EXPECT_EQ(bb->get<int>("b"), 2);

  EXPECT_NO_THROW({
    bb->unsubscribe(0);
    bb->unsubscribe(999999);
  });
}

// 验证多线程并发读写根黑板与子黑板无竞争异常（用例 T2-F04-05）
TEST(Tier2_F04_Blackboard, T2_F04_05_ConcurrentScopeContention) {
  // 根黑板实例
  std::shared_ptr<Blackboard> root = Blackboard::createRoot();
  root->set<int>("shared_k", 0);
  // 子黑板实例
  std::shared_ptr<Blackboard> child = root->createChildScope();
  child->set<int>("child_k", 0);

  // 并发线程列表
  std::vector<std::thread> threads;
  for (int w = 0; w < 4; ++w) {
    threads.emplace_back([root, child, w]() {
      for (int i = 0; i < 250; ++i) {
        root->set<int>("shared_k", w * 1000 + i);
        child->set<int>("child_k", i);
      }
    });
  }
  for (int r = 0; r < 4; ++r) {
    threads.emplace_back([child]() {
      for (int i = 0; i < 250; ++i) {
        int val = 0;
        EXPECT_TRUE(child->tryGet<int>("shared_k", val));
        (void)child->keys(true);
        (void)child->dumpSummary(true);
      }
    });
  }
  for (std::size_t i = 0; i < threads.size(); ++i) {
    threads[i].join();
  }
}

// 验证未设置任何回调的 LambdaState 可安全完成完整生命周期（用例 T2-F05-01）
TEST(Tier2_F05_StatesContextEvents, T2_F05_01_EmptyLambdaStateSafe) {
  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addLambdaState("empty", [](LambdaState&) {})
      .addLambdaState("done", [](LambdaState&) {})
      .setInitialState("empty");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  ASSERT_EQ(sm->switchTask("done", PreemptPolicy::Graceful), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "done");
}

// 验证无负载黑板与空来源字符串的事件可正常触发转移（用例 T2-F05-02）
TEST(Tier2_F05_StatesContextEvents, T2_F05_02_NullPayloadEmptySourceEvent) {
  // 观测到的负载为空标志
  bool payload_is_null = false;
  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B",
                      [&payload_is_null](LambdaState& s) {
                        s.onEnter([&payload_is_null](StateContext& ctx) {
                          const Event* trig = ctx.triggerEvent();
                          ASSERT_NE(trig, nullptr);
                          payload_is_null = (trig->payload == nullptr);
                        });
                      })
      .setInitialState("A")
      .addTransition("A", "ev.min", "B");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent(Event::make("ev.min", EventPriority::Normal, "")),
            ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_TRUE(payload_is_null);
}

// 验证 isolate_local_blackboard 开关控制局部作用域隔离与非隔离语义（用例 T2-F05-03）
TEST(Tier2_F05_StatesContextEvents, T2_F05_03_IsolateLocalBlackboardToggle) {
  // 关闭隔离时的配置
  StateConfig non_iso_cfg;
  non_iso_cfg.isolate_local_blackboard = false;
  // 启用隔离时的配置
  StateConfig iso_cfg;
  iso_cfg.isolate_local_blackboard = true;

  // 在 B 中是否可见 x 的标志
  bool b_saw_x_non_iso = false;
  // 在 C 中是否可见 y 的标志
  bool c_saw_y_iso = true;

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addLambdaState("A",
                      [](LambdaState& s) {
                        s.onEnter([](StateContext& ctx) {
                          ctx.localBlackboard().set<int>("x", 1);
                        });
                      },
                      builtin::kRootStateId, non_iso_cfg)
      .addLambdaState("B",
                      [&b_saw_x_non_iso](LambdaState& s) {
                        s.onEnter([&b_saw_x_non_iso](StateContext& ctx) {
                          b_saw_x_non_iso = ctx.blackboard().has("x");
                          ctx.localBlackboard().set<int>("y", 2);
                        });
                      },
                      builtin::kRootStateId, iso_cfg)
      .addLambdaState("C",
                      [&c_saw_y_iso](LambdaState& s) {
                        s.onEnter([&c_saw_y_iso](StateContext& ctx) {
                          c_saw_y_iso = ctx.blackboard().has("y");
                        });
                      })
      .setInitialState("A")
      .addTransition("A", "ev.to_b", "B")
      .addTransition("B", "ev.to_c", "C");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.to_b"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.to_c"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);

  EXPECT_TRUE(b_saw_x_non_iso);
  EXPECT_FALSE(c_saw_y_iso);
}

// 验证 Guard 返回 false 时阻断转移且不执行动作与退出（用例 T2-F05-04）
TEST(Tier2_F05_StatesContextEvents, T2_F05_04_GuardRejectionBehavior) {
  // 转移动作执行计数
  int action_count = 0;
  // 状态 A 退出计数
  int a_exit_count = 0;
  // 观测器实例
  std::shared_ptr<RecordingObserver> obs =
      std::make_shared<RecordingObserver>();

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addLambdaState("A",
                      [&a_exit_count](LambdaState& s) {
                        s.onExit([&a_exit_count](StateContext&) { ++a_exit_count; });
                      })
      .addLambdaState("B", [](LambdaState&) {})
      .setInitialState("A")
      .addTransition(
          "A", "ev.go", "B",
          [](const StateContext&, const Event&) { return false; },
          [&action_count](StateContext&, const Event&) { ++action_count; })
      .addObserver(obs);

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.go"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);

  EXPECT_EQ(sm->currentLeafState(), "A");
  EXPECT_EQ(action_count, 0);
  EXPECT_EQ(a_exit_count, 0);
  ASSERT_EQ(obs->rejected.size(), 1u);
}

// 验证 TransitionActionFn 在 onExit 之后、onEnter 之前执行且可读负载（用例 T2-F05-05）
TEST(Tier2_F05_StatesContextEvents, T2_F05_05_TransitionActionOrderAndPayload) {
  // 记录回调执行顺序列表
  std::vector<std::string> seq;
  // 动作中读取到的负载参数
  int action_seen_val = 0;

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addLambdaState("A",
                      [&seq](LambdaState& s) {
                        s.onExit([&seq](StateContext&) { seq.push_back("exit:A"); });
                      })
      .addLambdaState("B",
                      [&seq](LambdaState& s) {
                        s.onEnter([&seq](StateContext&) { seq.push_back("enter:B"); });
                      })
      .setInitialState("A")
      .addTransition("A", "ev.go", "B", nullptr,
                     [&seq, &action_seen_val](StateContext&, const Event& ev) {
                       seq.push_back("action");
                       if (ev.payload) {
                         action_seen_val = ev.payload->getOr<int>("val", 0);
                       }
                     });

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 构造带负载参数的事件
  Event ev = Event::make("ev.go");
  ev.payload = Blackboard::createRoot();
  ev.payload->set<int>("val", 77);
  ASSERT_EQ(sm->postEvent(ev), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);

  EXPECT_EQ(seq, (std::vector<std::string>{"exit:A", "action", "enter:B"}));
  EXPECT_EQ(action_seen_val, 77);
}

}  // 结束匿名命名空间
