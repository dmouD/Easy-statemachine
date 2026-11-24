#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/clock.hpp"
#include "easy_sm/core/event.hpp"
#include "easy_sm/core/hooks.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/logger.hpp"
#include "easy_sm/core/state.hpp"
#include "easy_sm/core/state_context.hpp"
#include "easy_sm/core/state_machine.hpp"
#include "easy_sm/core/task_registry.hpp"
#include "easy_sm/core/transition.hpp"
#include "easy_sm/core/types.hpp"
#include "easy_sm/core/visualizer.hpp"

namespace {

using namespace easy_sm::core;

// 用于测试自定义黑板序列化的二维航点结构体
struct CustomWaypoint {
  // 横坐标数值
  int x{0};

  // 纵坐标数值
  int y{0};
};

// 验证枚举数值与内置事件常量契约（用例 T1-F02-01）
TEST(Tier1_F02_TypesClockLogger, T1_F02_01_EnumsAndBuiltinConstants) {
  EXPECT_EQ(static_cast<int>(ErrorCode::Ok), 0);
  EXPECT_EQ(static_cast<int>(EventPriority::Low), 0);
  EXPECT_EQ(static_cast<int>(EventPriority::Normal), 1);
  EXPECT_EQ(static_cast<int>(EventPriority::High), 2);
  EXPECT_EQ(static_cast<int>(EventPriority::Critical), 3);
  EXPECT_EQ(static_cast<int>(UpdateResult::Idle), 0);
  EXPECT_EQ(static_cast<int>(UpdateResult::Running), 1);
  EXPECT_EQ(static_cast<int>(UpdateResult::Succeeded), 2);
  EXPECT_EQ(static_cast<int>(UpdateResult::Failed), 3);
  EXPECT_EQ(static_cast<int>(PreemptPolicy::RejectIfBusy), 0);
  EXPECT_EQ(static_cast<int>(PreemptPolicy::Graceful), 1);
  EXPECT_EQ(static_cast<int>(PreemptPolicy::ForceImmediate), 2);
  EXPECT_EQ(static_cast<int>(PreemptAck::Immediate), 0);
  EXPECT_EQ(static_cast<int>(PreemptAck::AsyncCleanup), 1);
  EXPECT_EQ(static_cast<int>(HistoryMode::None), 0);
  EXPECT_EQ(static_cast<int>(HistoryMode::Shallow), 1);
  EXPECT_EQ(static_cast<int>(HistoryMode::Deep), 2);
  EXPECT_EQ(static_cast<int>(TransitionKind::External), 0);
  EXPECT_EQ(static_cast<int>(TransitionKind::Internal), 1);
  EXPECT_EQ(static_cast<int>(TransitionKind::Local), 2);

  EXPECT_STREQ(builtin::kRootStateId, "root");
  EXPECT_STREQ(builtin::kEventStateSucceeded, "__sm.state.succeeded");
  EXPECT_STREQ(builtin::kEventStateFailed, "__sm.state.failed");
  EXPECT_STREQ(builtin::kEventStateTimeout, "__sm.state.timeout");
  EXPECT_STREQ(builtin::kEventSwitchTask, "__sm.cmd.switch_task");
}

// 验证 SteadyClock 实时单调推进（用例 T1-F02-02）
TEST(Tier1_F02_TypesClockLogger, T1_F02_02_SteadyClockMonotonicity) {
  // 系统单调时钟实例
  SteadyClock clock;
  // 起始时间点样本
  const TimePoint t1 = clock.now();
  std::this_thread::sleep_for(std::chrono::milliseconds(12));
  // 结束时间点样本
  const TimePoint t2 = clock.now();
  EXPECT_GE(t2, t1);
  EXPECT_GE(t2 - t1, std::chrono::milliseconds(10));
}

// 验证 MockClock 可控推进时间（用例 T1-F02-03）
TEST(Tier1_F02_TypesClockLogger, T1_F02_03_MockClockAdvance) {
  // 可控模拟时钟实例
  MockClock clock;
  // 初始时间基准点
  const TimePoint t0 = clock.now();
  clock.advance(std::chrono::milliseconds(250));
  clock.advance(std::chrono::milliseconds(750));
  EXPECT_EQ(clock.now() - t0, std::chrono::milliseconds(1000));
}

// 验证 NullLogger 无异常静默吞吐日志（用例 T1-F02-04）
TEST(Tier1_F02_TypesClockLogger, T1_F02_04_NullLoggerNoOp) {
  // 空日志器实例
  NullLogger logger;
  EXPECT_NO_THROW({
    logger.info("a");
    logger.warn("b");
    logger.error("c");
    logger.debug("d");
  });
}

// 验证 ConsoleLogger 格式化输出各级日志（用例 T1-F02-05）
TEST(Tier1_F02_TypesClockLogger, T1_F02_05_ConsoleLoggerOutputs) {
  // 标准控制台日志器实例
  ConsoleLogger logger(LogLevel::Debug);
  testing::internal::CaptureStdout();
  testing::internal::CaptureStderr();
  logger.info("hello_sm_info");
  logger.warn("hello_sm_warn");
  logger.error("hello_sm_error");
  // 捕获到的标准输出文本
  const std::string out_str = testing::internal::GetCapturedStdout();
  // 捕获到的标准错误文本
  const std::string err_str = testing::internal::GetCapturedStderr();
  // 合并后的日志输出文本
  const std::string combined = out_str + err_str;
  EXPECT_NE(combined.find("hello_sm_info"), std::string::npos);
  EXPECT_NE(combined.find("hello_sm_warn"), std::string::npos);
  EXPECT_NE(combined.find("hello_sm_error"), std::string::npos);
}

// 验证默认构造 CancelToken 为未取消状态（用例 T1-F03-01）
TEST(Tier1_F03_CancelTokenEpoch, T1_F03_01_DefaultCancelToken) {
  // 默认空取消令牌
  CancelToken tok;
  // 回调触发计数
  int cb_count = 0;
  tok.onCancel([&cb_count]() { ++cb_count; });
  EXPECT_FALSE(tok.isCancelled());
  EXPECT_EQ(tok.epoch(), 0u);
  EXPECT_EQ(cb_count, 0);
}

// 验证 CancelSource 取消信号跨拷贝令牌传播（用例 T1-F03-02）
TEST(Tier1_F03_CancelTokenEpoch, T1_F03_02_CancelSourcePropagation) {
  // 指定世代号的取消源
  CancelSource src(7);
  // 派生的第一个取消令牌
  CancelToken t1 = src.token();
  // 拷贝出的第二个取消令牌
  CancelToken t2 = t1;

  EXPECT_FALSE(src.isCancelled());
  EXPECT_FALSE(t1.isCancelled());
  EXPECT_FALSE(t2.isCancelled());
  EXPECT_EQ(t1.epoch(), 7u);
  EXPECT_EQ(t2.epoch(), 7u);

  src.cancel();
  EXPECT_TRUE(src.isCancelled());
  EXPECT_TRUE(t1.isCancelled());
  EXPECT_TRUE(t2.isCancelled());
}

// 验证取消前注册的多个回调在 cancel 时各执行一次（用例 T1-F03-03）
TEST(Tier1_F03_CancelTokenEpoch, T1_F03_03_PreCancelCallbacks) {
  // 取消源实例
  CancelSource src(1);
  // 关联取消令牌
  CancelToken tok = src.token();
  // 第一个回调计数
  int c1 = 0;
  // 第二个回调计数
  int c2 = 0;
  tok.onCancel([&c1]() { ++c1; });
  tok.onCancel([&c2]() { ++c2; });
  EXPECT_EQ(c1, 0);
  EXPECT_EQ(c2, 0);

  src.cancel();
  EXPECT_EQ(c1, 1);
  EXPECT_EQ(c2, 1);
}

// 验证取消后注册回调在 onCancel 返回前同步触发（用例 T1-F03-04）
TEST(Tier1_F03_CancelTokenEpoch, T1_F03_04_PostCancelSynchronousTrigger) {
  // 取消源实例
  CancelSource src(2);
  src.cancel();
  // 回调执行计数
  int count = 0;
  src.token().onCancel([&count]() { ++count; });
  EXPECT_EQ(count, 1);
}

// 验证 StateContext 单调递增执行世代号与当前世代事件投递（用例 T1-F03-05）
TEST(Tier1_F03_CancelTokenEpoch, T1_F03_05_MonotonicEpochAndPostIfCurrent) {
  // 状态 A 执行世代号
  ExecutionEpoch e1 = 0;
  // 状态 B 执行世代号
  ExecutionEpoch e2 = 0;
  // 状态 B 中投递当前世代事件的返回值
  bool post_ok = false;
  // 状态 C 进入标志
  bool entered_c = false;

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addLambdaState("A",
                      [&e1](LambdaState& s) {
                        s.onEnter([&e1](StateContext& ctx) { e1 = ctx.epoch(); });
                      })
      .addLambdaState("B",
                      [&e2, &post_ok](LambdaState& s) {
                        s.onEnter([&e2, &post_ok](StateContext& ctx) {
                          e2 = ctx.epoch();
                          post_ok = ctx.postEventIfCurrent(e2, Event::make("ev.ok"));
                        });
                      })
      .addLambdaState("C",
                      [&entered_c](LambdaState& s) {
                        s.onEnter([&entered_c](StateContext&) { entered_c = true; });
                      })
      .setInitialState("A")
      .addTransition("A", "ev.next", "B")
      .addTransition("B", "ev.ok", "C");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.next"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_GT(e1, 0u);
  EXPECT_GT(e2, e1);
  EXPECT_TRUE(post_ok);
  EXPECT_TRUE(entered_c);
  EXPECT_EQ(sm->currentLeafState(), "C");
}

// 验证根黑板强类型读写、查询与删除接口（用例 T1-F04-01）
TEST(Tier1_F04_Blackboard, T1_F04_01_RootCrud) {
  // 根黑板实例
  std::shared_ptr<Blackboard> bb = Blackboard::createRoot();
  bb->set<int>("wp", 3);
  bb->set<std::string>("tag", "p1");

  // 读取到的整数输出变量
  int wp_val = 0;
  EXPECT_TRUE(bb->tryGet<int>("wp", wp_val));
  EXPECT_EQ(wp_val, 3);
  EXPECT_EQ(bb->getOr<int>("wp", 99), 3);
  EXPECT_EQ(bb->get<std::string>("tag"), "p1");
  EXPECT_TRUE(bb->has("wp"));
  EXPECT_TRUE(bb->hasType<int>("wp"));
  EXPECT_TRUE(bb->erase("tag"));
  EXPECT_FALSE(bb->has("tag"));
}

// 验证子作用域黑板继承父作用域并支持局部遮蔽（用例 T1-F04-02）
TEST(Tier1_F04_Blackboard, T1_F04_02_ChildScopeShadowing) {
  // 根黑板实例
  std::shared_ptr<Blackboard> root = Blackboard::createRoot();
  root->set<int>("speed", 10);
  // 子作用域黑板实例
  std::shared_ptr<Blackboard> child = root->createChildScope();

  EXPECT_EQ(child->get<int>("speed"), 10);
  child->set<int>("speed", 25);
  child->set<int>("local_k", 5);

  EXPECT_EQ(child->get<int>("speed"), 25);
  EXPECT_EQ(root->get<int>("speed"), 10);
  EXPECT_FALSE(root->has("local_k"));
}

// 验证深层子黑板通过 setGlobal 穿透写入根黑板（用例 T1-F04-03）
TEST(Tier1_F04_Blackboard, T1_F04_03_SetGlobalWriteThrough) {
  // 根黑板实例
  std::shared_ptr<Blackboard> root = Blackboard::createRoot();
  {
    // 子作用域黑板实例
    std::shared_ptr<Blackboard> child = root->createChildScope();
    // 孙作用域黑板实例
    std::shared_ptr<Blackboard> grandchild = child->createChildScope();
    grandchild->setGlobal<double>("batt", 88.5);
  }
  // 读取到的全局电量值
  double batt_val = 0.0;
  EXPECT_TRUE(root->tryGet<double>("batt", batt_val));
  EXPECT_DOUBLE_EQ(batt_val, 88.5);
}

// 验证黑板键变更订阅与取消订阅通知语义（用例 T1-F04-04）
TEST(Tier1_F04_Blackboard, T1_F04_04_SubscribeAndUnsubscribe) {
  // 黑板实例
  std::shared_ptr<Blackboard> bb = Blackboard::createRoot();
  // 回调触发次数
  int notify_count = 0;
  // 回调收到的键名
  std::string notified_key;
  // 订阅句柄标识
  const Blackboard::SubscriptionId sub_id =
      bb->subscribe("mode", [&notify_count, &notified_key](const std::string& k) {
        ++notify_count;
        notified_key = k;
      });
  bb->set<std::string>("mode", "auto");
  EXPECT_EQ(notify_count, 1);
  EXPECT_EQ(notified_key, "mode");

  bb->unsubscribe(sub_id);
  bb->set<std::string>("mode", "manual");
  EXPECT_EQ(notify_count, 1);
}

// 验证自定义序列化器注册与 dumpSummary 摘要导出（用例 T1-F04-05）
TEST(Tier1_F04_Blackboard, T1_F04_05_RegisterSerializerAndDumpSummary) {
  Blackboard::registerSerializer<CustomWaypoint>(
      [](const CustomWaypoint& pt) {
        return "(" + std::to_string(pt.x) + "," + std::to_string(pt.y) + ")";
      });
  // 根黑板实例
  std::shared_ptr<Blackboard> root = Blackboard::createRoot();
  root->set<CustomWaypoint>("wp", CustomWaypoint{1, 2});
  // 子作用域黑板实例
  std::shared_ptr<Blackboard> child = root->createChildScope();
  child->set<int>("local_id", 9);

  // 包含父作用域的摘要映射
  const std::unordered_map<std::string, std::string> full_map =
      child->dumpSummary(true);
  // 仅包含局部作用域的摘要映射
  const std::unordered_map<std::string, std::string> local_map =
      child->dumpSummary(false);

  ASSERT_EQ(full_map.count("wp"), 1u);
  EXPECT_EQ(full_map.at("wp"), "(1,2)");
  ASSERT_EQ(full_map.count("local_id"), 1u);
  EXPECT_EQ(full_map.at("local_id"), "9");
  EXPECT_EQ(local_map.count("wp"), 0u);
  ASSERT_EQ(local_map.count("local_id"), 1u);
  EXPECT_EQ(local_map.at("local_id"), "9");
}

// 验证 StateBase 默认虚方法行为（用例 T1-F05-01）
TEST(Tier1_F05_StatesContextEvents, T1_F05_01_StateBaseDefaults) {
  // 默认状态基类实例
  StateBase state("s1");
  // 默认状态上下文实例
  StateContext ctx;
  EXPECT_EQ(state.id(), "s1");
  EXPECT_FALSE(state.isComposite());
  EXPECT_TRUE(state.isPreemptable(ctx));
  EXPECT_EQ(state.onUpdate(ctx, Duration::zero()), UpdateResult::Idle);
  EXPECT_EQ(state.onPreemptRequested(ctx, "r"), PreemptAck::Immediate);
  EXPECT_EQ(state.onPreemptUpdate(ctx, Duration::zero()),
            PreemptCleanupStatus::CleanedUp);
}

// 验证 CompositeState 元数据访问接口（用例 T1-F05-02）
TEST(Tier1_F05_StatesContextEvents, T1_F05_02_CompositeStateAccessors) {
  // 复合状态实例
  CompositeState comp("patrol", "patrol/move", HistoryMode::Deep);
  EXPECT_EQ(comp.id(), "patrol");
  EXPECT_TRUE(comp.isComposite());
  EXPECT_EQ(comp.initialChild(), "patrol/move");
  EXPECT_EQ(comp.historyMode(), HistoryMode::Deep);
}

// 验证 LambdaState 六个流式生命周期与抢占回调均正确触发（用例 T1-F05-03）
TEST(Tier1_F05_StatesContextEvents, T1_F05_03_LambdaStateFluentHooks) {
  // 各个回调的触发计数标志
  int enter_cnt = 0;
  // 更新回调触发计数
  int update_cnt = 0;
  // 退出回调触发计数
  int exit_cnt = 0;
  // 可抢占性检查回调触发计数
  int preempt_check_cnt = 0;
  // 抢占请求回调触发计数
  int preempt_req_cnt = 0;
  // 异步清理回调触发计数
  int preempt_upd_cnt = 0;

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addLambdaState(
          "ls",
          [&](LambdaState& s) {
            s.onEnter([&](StateContext&) { ++enter_cnt; })
                .onUpdate([&](StateContext&, Duration) {
                  ++update_cnt;
                  return UpdateResult::Running;
                })
                .onExit([&](StateContext&) { ++exit_cnt; })
                .preemptable([&](const StateContext&) {
                  ++preempt_check_cnt;
                  return true;
                })
                .onPreemptRequested([&](StateContext&, const std::string&) {
                  ++preempt_req_cnt;
                  return PreemptAck::AsyncCleanup;
                })
                .onPreemptUpdate([&](StateContext&, Duration) {
                  ++preempt_upd_cnt;
                  return PreemptCleanupStatus::CleanedUp;
                });
          })
      .addLambdaState("next", [](LambdaState&) {})
      .setInitialState("ls");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  ASSERT_EQ(sm->switchTask("next", PreemptPolicy::Graceful, nullptr, "test"),
            ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);

  EXPECT_EQ(enter_cnt, 1);
  EXPECT_GE(update_cnt, 1);
  EXPECT_EQ(exit_cnt, 1);
  EXPECT_GE(preempt_check_cnt, 1);
  EXPECT_EQ(preempt_req_cnt, 1);
  EXPECT_GE(preempt_upd_cnt, 1);
}

// 验证携带强类型负载黑板的 Event 在目标状态中被完整读取（用例 T1-F05-04）
TEST(Tier1_F05_StatesContextEvents, T1_F05_04_EventPayloadPropagation) {
  // 捕获到的事件标识
  std::string seen_id;
  // 捕获到的事件来源
  std::string seen_source;
  // 捕获到的事件优先级
  EventPriority seen_prio = EventPriority::Low;
  // 捕获到的目标航点编号
  int seen_goal_id = -1;

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addLambdaState("A", [](LambdaState&) {})
      .addLambdaState("B",
                      [&](LambdaState& s) {
                        s.onEnter([&](StateContext& ctx) {
                          const Event* trig = ctx.triggerEvent();
                          ASSERT_NE(trig, nullptr);
                          seen_id = trig->id;
                          seen_source = trig->source;
                          seen_prio = trig->priority;
                          ASSERT_NE(trig->payload, nullptr);
                          seen_goal_id = trig->payload->get<int>("goal_id");
                        });
                      })
      .setInitialState("A")
      .addTransition("A", "ev.go", "B");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 构造带参数的事件对象
  Event ev = Event::make("ev.go", EventPriority::High, "test");
  ev.payload = Blackboard::createRoot();
  ev.payload->set<int>("goal_id", 42);
  ASSERT_EQ(sm->postEvent(ev), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);

  EXPECT_EQ(seen_id, "ev.go");
  EXPECT_EQ(seen_source, "test");
  EXPECT_EQ(seen_prio, EventPriority::High);
  EXPECT_EQ(seen_goal_id, 42);
}

// 验证 StateContext 内省属性与驻留时长计算（用例 T1-F05-05）
TEST(Tier1_F05_StatesContextEvents, T1_F05_05_StateContextIntrospection) {
  // 模拟时钟实例
  std::shared_ptr<MockClock> clock = std::make_shared<MockClock>();
  // 启动时触发事件是否为空指针
  bool startup_trigger_null = false;
  // 更新时获取到的状态标识
  StateId seen_state_id;
  // 更新时获取到的活跃路径
  std::vector<StateId> seen_path;
  // 更新时获取到的状态驻留时长
  Duration seen_dwell = Duration::zero();
  // 黑板与日志接口访问成功标志
  bool accessed_bb_and_log = false;

  // 状态机配置选项
  StateMachineOptions opts;
  opts.clock = clock;

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder.addCompositeState("comp", "comp/leaf")
      .addLambdaState(
          "comp/leaf",
          [&](LambdaState& s) {
            s.onEnter([&](StateContext& ctx) {
              startup_trigger_null = (ctx.triggerEvent() == nullptr);
              ctx.localBlackboard().set<int>("local_v", 7);
              ctx.blackboard().setGlobal<int>("global_v", 8);
            });
            s.onUpdate([&](StateContext& ctx, Duration) {
              seen_state_id = ctx.stateId();
              seen_path = ctx.activeStatePath();
              seen_dwell = ctx.timeInState();
              accessed_bb_and_log =
                  (ctx.localBlackboard().get<int>("local_v") == 7 &&
                   ctx.blackboard().get<int>("global_v") == 8);
              ctx.logger().info("context_ok");
              return UpdateResult::Running;
            });
          },
          "comp")
      .setInitialState("comp");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  clock->advance(std::chrono::milliseconds(100));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);

  EXPECT_TRUE(startup_trigger_null);
  EXPECT_EQ(seen_state_id, "comp/leaf");
  EXPECT_EQ(seen_path, (std::vector<StateId>{"root", "comp", "comp/leaf"}));
  EXPECT_EQ(seen_dwell, std::chrono::milliseconds(100));
  EXPECT_TRUE(accessed_bb_and_log);
}

}  // 结束匿名命名空间
