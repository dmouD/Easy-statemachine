#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <utility>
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

// 用于在异步抢占测试中记录超时回调通知的轻量级观测器
class PreemptTimeoutObserver : public IStateMachineObserver {
 public:
  // 记录触发超时回调的状态标识与时长
  void onTimeout(const StateId& state_id, Duration) override {
    timeout_states.push_back(state_id);
  }

  // 记录收到抢占开始通知的起始状态与目标状态
  void onPreemptStart(const StateId& from,
                      const StateId& target,
                      const std::string& reason) override {
    preempt_records.push_back(from + "->" + target + ":" + reason);
  }

  // 记录运行时错误码与描述信息
  void onError(ErrorCode code, const std::string& msg) override {
    error_records.push_back(std::make_pair(code, msg));
  }

  // 已触发超时的状态标识列表
  std::vector<StateId> timeout_states;

  // 已记录的抢占开始事件摘要列表
  std::vector<std::string> preempt_records;

  // 已记录的运行时错误码与描述列表
  std::vector<std::pair<ErrorCode, std::string>> error_records;
};

// 支持模拟两阶段异步清理及记录取消令牌与理由的测试状态类
class AsyncCleanupState : public StateBase {
 public:
  // 构造指定标识的异步抢占清理状态
  explicit AsyncCleanupState(const StateId& id) : StateBase(id) {}

  // 进入状态时注册取消令牌回调
  void onEnter(StateContext& ctx) override {
    cancel_callback_count = 0;
    preempt_update_count = 0;
    on_update_count = 0;
    exited = false;
    ctx.cancelToken().onCancel(
        [this]() { ++cancel_callback_count; });
  }

  // 周期更新时递增计数并返回预设结果
  UpdateResult onUpdate(StateContext&, Duration) override {
    ++on_update_count;
    return update_result;
  }

  // 收到抢占请求时记录理由并返回预设响应策略
  PreemptAck onPreemptRequested(StateContext&,
                                const std::string& reason) override {
    last_reason = reason;
    return preempt_ack;
  }

  // 异步清理期间逐步推进直到达到预设步数
  PreemptCleanupStatus onPreemptUpdate(StateContext&, Duration) override {
    ++preempt_update_count;
    if (cleanup_steps_needed >= 0 &&
        preempt_update_count >= cleanup_steps_needed) {
      return PreemptCleanupStatus::CleanedUp;
    }
    return PreemptCleanupStatus::InProgress;
  }

  // 退出状态时标记已退出
  void onExit(StateContext&) override { exited = true; }

  // 每次 onUpdate 返回的状态结果
  UpdateResult update_result{UpdateResult::Idle};

  // 收到抢占请求时返回的确认类型
  PreemptAck preempt_ack{PreemptAck::AsyncCleanup};

  // 完成异步清理所需的步数（负数表示永不主动完成以测试超时）
  int cleanup_steps_needed{3};

  // 取消令牌回调触发次数
  int cancel_callback_count{0};

  // 异步清理更新调用次数
  int preempt_update_count{0};

  // 正常周期更新调用次数
  int on_update_count{0};

  // 最近一次收到的抢占理由字符串
  std::string last_reason;

  // 是否已执行 onExit 回调
  bool exited{false};
};

// 被丢弃的负载在析构时重入投递，不能持有队列锁
TEST(PreemptionQueueTest, DiscardedPayloadCanPostEvent) {
  // 记录各次释放负载时重入投递的返回值
  std::vector<ErrorCode> results;
  // 保留两个槽位，分别覆盖满队挤出和强切淘汰
  StateMachineOptions opts;
  opts.max_event_queue_size = 2;
  // 构造可在两个状态间强切的测试状态机
  StateMachineBuilder builder(opts);
  builder.addLambdaState("a", nullptr).addLambdaState("b", nullptr).setInitialState("a");
  // 先启动状态机，再构造绑定重入逻辑的事件负载
  auto sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  // 负载释放时向同一队列投递普通事件
  auto make_payload = [&]() {
    // 仅由队列持有的参数黑板
    auto payload = Blackboard::createRoot();
    payload->set("cleanup", std::shared_ptr<void>(nullptr, [&](void*) {
      results.push_back(sm->postEvent("released"));
    }));
    return payload;
  };

  // 紧急事件替换低优先级条目后队列仍满
  ASSERT_EQ(sm->postEvent(Event("low", EventPriority::Low, "", make_payload())),
            ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("normal"), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("urgent", EventPriority::Critical), ErrorCode::Ok);
  EXPECT_EQ(results, (std::vector<ErrorCode>{ErrorCode::QueueFull}));
  ASSERT_EQ(sm->processEvents(), 2u);

  // 强切淘汰旧任务后腾出槽位，释放负载时可以正常投递
  auto stale = sm->switchTaskAsync("a", PreemptPolicy::Graceful, make_payload());
  ASSERT_EQ(sm->switchTask("b", PreemptPolicy::ForceImmediate), ErrorCode::Ok);
  EXPECT_EQ(sm->processEvents(), 2u);
  EXPECT_EQ(stale.get(), ErrorCode::PreemptRejected);
  ASSERT_EQ(results.size(), 2u);
  EXPECT_EQ(results.back(), ErrorCode::Ok);

  // 停止时先关闭队列，再释放仍未消费的事件
  ASSERT_EQ(sm->postEvent(Event("last", EventPriority::Low, "", make_payload())),
            ErrorCode::Ok);
  ASSERT_EQ(sm->stop(), ErrorCode::Ok);
  ASSERT_EQ(results.size(), 3u);
  EXPECT_EQ(results.back(), ErrorCode::NotStarted);
}

// 验证有界优先级队列按 (priority, -seq) 排序且同优先级严格 FIFO
TEST(PreemptionQueueTest, BoundedPriorityQueueOrderingAndFifo) {
  // 按执行顺序记录事件标签的日志数组
  std::vector<std::string> exec_order;

  // 辅助函数：将指定标签的内部转移规则绑定到 hub 状态
  auto add_hub_rule = [&exec_order](StateMachineBuilder& builder,
                                    const EventId& ev_id,
                                    const std::string& tag) {
    builder.addTransition(TransitionRule(
        "hub", ev_id, "", TransitionKind::Internal, nullptr,
        [&exec_order, tag](StateContext&, const Event&) {
          exec_order.push_back(tag);
        }));
  };

  // 构建带有多个内部转移规则的中心状态机
  StateMachineBuilder builder;
  builder.addLambdaState("hub", [](LambdaState&) {}).setInitialState("hub");
  add_hub_rule(builder, "ev.l1", "l1");
  add_hub_rule(builder, "ev.l2", "l2");
  add_hub_rule(builder, "ev.n1", "n1");
  add_hub_rule(builder, "ev.n2", "n2");
  add_hub_rule(builder, "ev.h1", "h1");
  add_hub_rule(builder, "ev.h2", "h2");
  add_hub_rule(builder, "ev.c1", "c1");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 按混合顺序投递 7 个不同优先级事件
  ASSERT_EQ(sm->postEvent("ev.l1", EventPriority::Low), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.n1", EventPriority::Normal), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.h1", EventPriority::High), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.n2", EventPriority::Normal), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.l2", EventPriority::Low), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.h2", EventPriority::High), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.c1", EventPriority::Critical), ErrorCode::Ok);

  // 先分批消费前 3 个事件，应严格为 c1, h1, h2
  EXPECT_EQ(sm->processEvents(3), static_cast<std::size_t>(3));
  const std::vector<std::string> first_batch{"c1", "h1", "h2"};
  EXPECT_EQ(exec_order, first_batch);

  // 再消费剩余事件，应严格为 n1, n2, l1, l2
  EXPECT_EQ(sm->processEvents(10), static_cast<std::size_t>(4));
  const std::vector<std::string> full_order{"c1", "h1", "h2", "n1",
                                            "n2", "l1", "l2"};
  EXPECT_EQ(exec_order, full_order);
}

// 验证队列容量上限、QueueFull 拒绝以及 Critical 急停挤出低优先级与不丢弃保障
TEST(PreemptionQueueTest, QueueFullAndCriticalEviction) {
  // 记录实际被执行事件的日志数组
  std::vector<std::string> executed;

  // 配置最大队列长度为 3
  StateMachineOptions opts;
  opts.max_event_queue_size = 3;

  // 构建可记录不同事件的测试状态机
  StateMachineBuilder builder(opts);
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("target", [](LambdaState&) {})
      .setInitialState("idle")
      .addTransition(TransitionRule(
          "idle", "ev.low", "", TransitionKind::Internal, nullptr,
          [&executed](StateContext&, const Event&) {
            executed.push_back("ev.low");
          }))
      .addTransition(TransitionRule(
          "idle", "ev.norm", "", TransitionKind::Internal, nullptr,
          [&executed](StateContext&, const Event&) {
            executed.push_back("ev.norm");
          }))
      .addTransition(TransitionRule(
          "idle", "ev.high", "", TransitionKind::Internal, nullptr,
          [&executed](StateContext&, const Event&) {
            executed.push_back("ev.high");
          }))
      .addTransition(TransitionRule(
          "idle", "ev.estop", "", TransitionKind::Internal, nullptr,
          [&executed](StateContext&, const Event&) {
            executed.push_back("ev.estop");
          }));

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 填满容量为 3 的队列
  EXPECT_EQ(sm->postEvent("ev.low", EventPriority::Low), ErrorCode::Ok);
  EXPECT_EQ(sm->postEvent("ev.norm", EventPriority::Normal), ErrorCode::Ok);
  EXPECT_EQ(sm->postEvent("ev.high", EventPriority::High), ErrorCode::Ok);

  // 队列已满时投递普通事件应返回 QueueFull
  EXPECT_EQ(sm->postEvent("ev.drop", EventPriority::Normal),
            ErrorCode::QueueFull);

  // 投递 Critical 事件应挤掉最低优先级 ev.low 并返回 Ok
  EXPECT_EQ(sm->postEvent("ev.estop", EventPriority::Critical), ErrorCode::Ok);

  sm->processEvents();
  const std::vector<std::string> expected{"ev.estop", "ev.high", "ev.norm"};
  EXPECT_EQ(executed, expected);

  // 额外验证：当队列被较低优先级异步切换占满时，Critical 事件挤掉后应将其 future 结算为 QueueFull
  std::future<ErrorCode> switch_fut =
      sm->switchTaskAsync("target", PreemptPolicy::Graceful);
  EXPECT_EQ(sm->postEvent("ev.high", EventPriority::High), ErrorCode::Ok);
  EXPECT_EQ(sm->postEvent("ev.high", EventPriority::High), ErrorCode::Ok);
  // 此时队列中优先级分别为 High(switch), High, High，Critical 挤掉最早入队的 High(switch)
  EXPECT_EQ(sm->postEvent("ev.estop", EventPriority::Critical), ErrorCode::Ok);
  EXPECT_EQ(switch_fut.wait_for(std::chrono::seconds(0)),
            std::future_status::ready);
  EXPECT_EQ(switch_fut.get(), ErrorCode::QueueFull);

  // 排空后验证全部 Critical 满队时新来的 Critical 依然不会被丢弃
  sm->processEvents();
  executed.clear();
  EXPECT_EQ(sm->postEvent("ev.estop", EventPriority::Critical), ErrorCode::Ok);
  EXPECT_EQ(sm->postEvent("ev.estop", EventPriority::Critical), ErrorCode::Ok);
  EXPECT_EQ(sm->postEvent("ev.estop", EventPriority::Critical), ErrorCode::Ok);
  EXPECT_EQ(sm->postEvent("ev.estop", EventPriority::Critical), ErrorCode::Ok);
  EXPECT_EQ(sm->processEvents(), static_cast<std::size_t>(4));
  EXPECT_EQ(executed.size(), static_cast<std::size_t>(4));
}

// 验证 WakeupCallback 无死锁调用以及状态回调内重入 postEvent 的严格 RTC 语义
TEST(PreemptionQueueTest, WakeupCallbackAndReentrantPostEvent) {
  // 记录唤醒回调被触发的次数
  std::atomic<int> wakeup_count{0};
  // 记录回调函数内观测到的状态机运行状态
  bool saw_running_in_wakeup = false;
  // 记录严格 Run-to-Completion 顺序的轨迹数组
  std::vector<std::string> trace_log;

  // 在选项中配置初始唤醒回调
  StateMachineOptions opts;
  StateMachine* raw_sm = nullptr;
  opts.wakeup_callback = [&wakeup_count, &saw_running_in_wakeup, &raw_sm]() {
    ++wakeup_count;
    if (raw_sm != nullptr) {
      // 在唤醒回调中查询状态机接口，验证内部队列锁已释放无死锁
      saw_running_in_wakeup = raw_sm->isRunning();
    }
  };

  // 构建在 onEnter 内重入投递事件的链式状态机
  StateMachineBuilder builder(opts);
  builder
      .addLambdaState("s1",
                      [&trace_log](LambdaState& s) {
                        s.onEnter([&trace_log](StateContext& ctx) {
                          trace_log.push_back("s1_enter_begin");
                          ctx.postEvent("ev.auto_next");
                          trace_log.push_back("s1_enter_end");
                        });
                        s.onExit([&trace_log](StateContext&) {
                          trace_log.push_back("s1_exit");
                        });
                      })
      .addLambdaState("s2",
                      [&trace_log](LambdaState& s) {
                        s.onEnter([&trace_log](StateContext&) {
                          trace_log.push_back("s2_enter");
                        });
                      })
      .setInitialState("s1")
      .addTransition("s1", "ev.auto_next", "s2");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  raw_sm = sm.get();
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // s1_enter_end 必须先于 s1_exit 与 s2_enter，证明内部 postEvent 仅入队不递归
  EXPECT_GE(wakeup_count.load(), 1);
  EXPECT_TRUE(saw_running_in_wakeup);
  EXPECT_EQ(sm->currentLeafState(), "s1");
  const std::vector<std::string> before_process{"s1_enter_begin",
                                                "s1_enter_end"};
  EXPECT_EQ(trace_log, before_process);

  // 调度重入事件完成 s1 -> s2 转移
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "s2");
  const std::vector<std::string> after_process{
      "s1_enter_begin", "s1_enter_end", "s1_exit", "s2_enter"};
  EXPECT_EQ(trace_log, after_process);
}

// 验证 switchTask / switchTaskAsync 的三种抢占策略、task_params 传递与 stop 回执结算
TEST(PreemptionQueueTest, SwitchTaskAndAsyncPoliciesAndStopSettlement) {
  // 1. 当 allow_direct_task_switch=false 时应拒绝直切任务
  {
    StateMachineOptions opts;
    opts.allow_direct_task_switch = false;
    StateMachineBuilder builder(opts);
    builder.addLambdaState("a", [](LambdaState&) {})
        .addLambdaState("b", [](LambdaState&) {})
        .setInitialState("a");
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);
    EXPECT_EQ(sm->switchTask("b"), ErrorCode::TransitionRejected);
    std::future<ErrorCode> fut = sm->switchTaskAsync("b");
    EXPECT_EQ(fut.wait_for(std::chrono::seconds(0)),
              std::future_status::ready);
    EXPECT_EQ(fut.get(), ErrorCode::TransitionRejected);
  }

  // 2. 不可抢占状态与 Running 忙态下的 RejectIfBusy/Graceful/ForceImmediate 策略验证
  {
    // 控制 busy 状态是否允许被抢占与周期更新返回值的开关
    bool busy_preemptable = false;
    UpdateResult busy_update_res = UpdateResult::Idle;
    // 忙状态收到取消信号的累计次数
    int busy_cancel_count = 0;
    // 目标状态从切换参数黑板中读取的任务编号
    int target_goal_id = -1;

    StateMachineBuilder builder;
    builder
        .addLambdaState("busy",
                        [&](LambdaState& s) {
                          s.preemptable([&busy_preemptable](const StateContext&) {
                             return busy_preemptable;
                           })
                              .onEnter([&busy_cancel_count](StateContext& ctx) {
                                ctx.cancelToken().onCancel(
                                    [&busy_cancel_count]() {
                                      ++busy_cancel_count;
                                    });
                              })
                              .onUpdate([&busy_update_res](StateContext&,
                                                           Duration) {
                                return busy_update_res;
                              });
                        })
        .addLambdaState("target",
                        [&target_goal_id](LambdaState& s) {
                          s.onEnter([&target_goal_id](StateContext& ctx) {
                            if (ctx.triggerEvent() != nullptr &&
                                ctx.triggerEvent()->payload) {
                              ctx.triggerEvent()->payload->tryGet<int>(
                                  "goal_id", target_goal_id);
                            }
                          });
                        })
        .setInitialState("busy");

    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    // 不可抢占时 RejectIfBusy 与 Graceful 均应返回 PreemptRejected 且不触发 CancelToken
    std::future<ErrorCode> f1 =
        sm->switchTaskAsync("target", PreemptPolicy::RejectIfBusy);
    std::future<ErrorCode> f2 =
        sm->switchTaskAsync("target", PreemptPolicy::Graceful);
    sm->processEvents();
    EXPECT_EQ(f1.get(), ErrorCode::PreemptRejected);
    EXPECT_EQ(f2.get(), ErrorCode::PreemptRejected);
    EXPECT_EQ(sm->currentLeafState(), "busy");
    EXPECT_EQ(busy_cancel_count, 0);

    // 即使状态改为可抢占，只要上次 onUpdate 为 Running，RejectIfBusy 仍应在取消前拒绝
    busy_preemptable = true;
    busy_update_res = UpdateResult::Running;
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    std::future<ErrorCode> f_busy_running =
        sm->switchTaskAsync("target", PreemptPolicy::RejectIfBusy);
    sm->processEvents();
    EXPECT_EQ(f_busy_running.get(), ErrorCode::PreemptRejected);
    EXPECT_EQ(sm->currentLeafState(), "busy");
    EXPECT_EQ(busy_cancel_count, 0);

    // 恢复为不可抢占后使用 ForceImmediate 强制切换并验证 task_params 传递
    busy_preemptable = false;
    std::shared_ptr<Blackboard> params = Blackboard::createRoot();
    params->set<int>("goal_id", 77);
    std::future<ErrorCode> f_force = sm->switchTaskAsync(
        "target", PreemptPolicy::ForceImmediate, params, "estop");
    sm->processEvents();
    EXPECT_EQ(f_force.get(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "target");
    EXPECT_EQ(busy_cancel_count, 1);
    EXPECT_EQ(target_goal_id, 77);
  }

  // 3. 在 PendingPreempt 清理未完成时调用 stop()，挂起的 future 必须立即结算
  {
    std::shared_ptr<AsyncCleanupState> async_busy =
        std::make_shared<AsyncCleanupState>("async_busy");
    async_busy->cleanup_steps_needed = -1;

    StateMachineBuilder builder;
    builder.addState(async_busy)
        .addLambdaState("target", [](LambdaState&) {})
        .setInitialState("async_busy");

    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    std::future<ErrorCode> fut =
        sm->switchTaskAsync("target", PreemptPolicy::Graceful, nullptr, "halt");
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_TRUE(sm->isPreempting());

    ASSERT_EQ(sm->stop(), ErrorCode::Ok);
    EXPECT_FALSE(sm->isPreempting());
    ASSERT_EQ(fut.wait_for(std::chrono::seconds(1)), std::future_status::ready);
    EXPECT_EQ(fut.get(), ErrorCode::NotStarted);
  }
}

// 验证两阶段协作式抢占推进、preempt_timeout 超时兜底以及 Critical 急停打断抢占
TEST(PreemptionQueueTest, TwoPhaseCooperativePreemptionAndTimeout) {
  // 1. 协作清理成功路径
  {
    std::shared_ptr<MockClock> mock_clock = std::make_shared<MockClock>();
    std::shared_ptr<AsyncCleanupState> nav =
        std::make_shared<AsyncCleanupState>("nav");
    nav->cleanup_steps_needed = 3;
    std::shared_ptr<PreemptTimeoutObserver> obs =
        std::make_shared<PreemptTimeoutObserver>();

    StateMachineOptions opts;
    opts.clock = mock_clock;
    StateMachineBuilder builder(opts);
    builder.addState(nav)
        .addLambdaState("dock", [](LambdaState&) {})
        .addObserver(obs)
        .setInitialState("nav");

    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    std::future<ErrorCode> fut = sm->switchTaskAsync(
        "dock", PreemptPolicy::Graceful, nullptr, "dock_now");

    // Tick 1 与 Tick 2：处于 PendingPreempt 清理阶段，不调用普通 onUpdate
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_TRUE(sm->isPreempting());
    EXPECT_EQ(nav->cancel_callback_count, 1);
    EXPECT_EQ(nav->last_reason, "dock_now");
    EXPECT_EQ(nav->on_update_count, 0);
    EXPECT_EQ(fut.wait_for(std::chrono::milliseconds(0)),
              std::future_status::timeout);

    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_TRUE(sm->isPreempting());
    EXPECT_EQ(nav->on_update_count, 0);
    EXPECT_EQ(fut.wait_for(std::chrono::milliseconds(0)),
              std::future_status::timeout);

    // Tick 3：返回 CleanedUp，完成退出 nav 与进入 dock，future 返回 Ok
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_FALSE(sm->isPreempting());
    EXPECT_TRUE(nav->exited);
    EXPECT_EQ(sm->currentLeafState(), "dock");
    ASSERT_EQ(fut.wait_for(std::chrono::milliseconds(0)),
              std::future_status::ready);
    EXPECT_EQ(fut.get(), ErrorCode::Ok);
  }

  // 2. 异步清理达到 preempt_timeout 强制退出路径
  {
    std::shared_ptr<MockClock> mock_clock = std::make_shared<MockClock>();
    std::shared_ptr<AsyncCleanupState> nav =
        std::make_shared<AsyncCleanupState>("nav");
    nav->cleanup_steps_needed = -1;
    std::shared_ptr<PreemptTimeoutObserver> obs =
        std::make_shared<PreemptTimeoutObserver>();

    StateMachineOptions opts;
    opts.clock = mock_clock;
    StateMachineBuilder builder(opts);
    builder
        .addState(nav, builtin::kRootStateId,
                  StateConfig(Duration::zero(), std::chrono::milliseconds(200)))
        .addLambdaState("dock", [](LambdaState&) {})
        .addObserver(obs)
        .setInitialState("nav");

    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    std::future<ErrorCode> fut =
        sm->switchTaskAsync("dock", PreemptPolicy::Graceful);
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_TRUE(sm->isPreempting());

    // 推进 199ms：尚未超时
    mock_clock->advance(std::chrono::milliseconds(199));
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_TRUE(sm->isPreempting());
    EXPECT_TRUE(obs->timeout_states.empty());

    // 再推进 1ms 达到 200ms：触发 onTimeout 并强制完成切换
    mock_clock->advance(std::chrono::milliseconds(1));
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_FALSE(sm->isPreempting());
    EXPECT_EQ(sm->currentLeafState(), "dock");
    ASSERT_EQ(obs->timeout_states.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(obs->timeout_states[0], "nav");
    ASSERT_EQ(fut.wait_for(std::chrono::milliseconds(0)),
              std::future_status::ready);
    EXPECT_EQ(fut.get(), ErrorCode::Ok);
  }

  // 3. PendingPreempt 清理期间收到 Critical 急停事件应立即覆盖抢占
  {
    std::shared_ptr<AsyncCleanupState> nav =
        std::make_shared<AsyncCleanupState>("nav");
    nav->cleanup_steps_needed = -1;

    StateMachineBuilder builder;
    builder.addState(nav)
        .addLambdaState("dock", [](LambdaState&) {})
        .addLambdaState("estop", [](LambdaState&) {})
        .setInitialState("nav")
        .addGlobalTransition("ev.estop", "estop");

    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    std::future<ErrorCode> dock_fut =
        sm->switchTaskAsync("dock", PreemptPolicy::Graceful);
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_TRUE(sm->isPreempting());

    // 投递 Critical 急停事件并调度
    ASSERT_EQ(sm->postEvent("ev.estop", EventPriority::Critical),
              ErrorCode::Ok);
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_FALSE(sm->isPreempting());
    EXPECT_EQ(sm->currentLeafState(), "estop");
    ASSERT_EQ(dock_fut.wait_for(std::chrono::milliseconds(0)),
              std::future_status::ready);
    EXPECT_EQ(dock_fut.get(), ErrorCode::PreemptRejected);
  }
}

// 验证 ExecutionEpoch 在入队阶段与出队执行前阶段的双重防串扰校验
TEST(PreemptionQueueTest, ExecutionEpochDoubleVerification) {
  // 保存状态进入时捕获的上下文副本，用于模拟延迟异步回调
  StateContext captured_a_ctx;
  StateContext captured_comp_ctx;
  // 状态 comp/c1 的执行世代号
  ExecutionEpoch epoch_a = 0;
  // 复合父状态 comp 的执行世代号
  ExecutionEpoch epoch_comp = 0;
  // 是否收到来自 comp/c1 的过期完成事件
  bool b_received_a_done = false;

  // 自定义复合状态以捕获父状态自身执行世代号
  class EpochCompState : public CompositeState {
   public:
    // 构造捕获世代号的复合状态
    EpochCompState(StateContext* out_ctx, ExecutionEpoch* out_ep)
        : CompositeState("comp", "comp/c1", HistoryMode::None),
          out_ctx_(out_ctx),
          out_ep_(out_ep) {}

    // 进入时保存父状态上下文与世代号
    void onEnter(StateContext& ctx) override {
      if (out_ctx_ != nullptr) {
        *out_ctx_ = ctx;
      }
      if (out_ep_ != nullptr) {
        *out_ep_ = ctx.epoch();
      }
    }

   private:
    // 输出父状态上下文副本的指针
    StateContext* out_ctx_{nullptr};

    // 输出父状态世代号的指针
    ExecutionEpoch* out_ep_{nullptr};
  };

  StateMachineBuilder final_builder;
  final_builder
      .addState(
          std::make_shared<EpochCompState>(&captured_comp_ctx, &epoch_comp))
      .addLambdaState("comp/c1",
                      [&](LambdaState& s) {
                        s.onEnter([&](StateContext& ctx) {
                          captured_a_ctx = ctx;
                          epoch_a = ctx.epoch();
                        });
                      },
                      "comp")
      .addLambdaState("comp/c2", [](LambdaState&) {}, "comp")
      .addLambdaState("outside", [](LambdaState&) {})
      .setInitialState("comp")
      .addTransition("comp/c1", "ev.abort", "outside")
      .addTransition("comp/c1", "ev.to_c2", "comp/c2")
      .addTransition("outside", "ev.a_done", "comp/c2", nullptr,
                     [&b_received_a_done](StateContext&, const Event&) {
                       b_received_a_done = true;
                     });

  std::unique_ptr<StateMachine> sm = final_builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 1. 第一重核验（同入队时仍在 comp/c1 -> true），但高优先级 ev.abort 先出队切到 outside，
  //    第二重核验（出队前发现 epoch_a 已失效）应静默丢弃 ev.a_done
  EXPECT_TRUE(captured_a_ctx.postEventIfCurrent(epoch_a, "ev.a_done",
                                                EventPriority::Normal));
  EXPECT_EQ(sm->postEvent("ev.abort", EventPriority::High), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "outside");
  EXPECT_FALSE(b_received_a_done);

  // 2. 第一重核验：状态已离开 comp/c1 后调用 postEventIfCurrent(epoch_a) 直接返回 false
  EXPECT_FALSE(captured_a_ctx.postEventIfCurrent(epoch_a, "ev.late"));
  EXPECT_FALSE(captured_comp_ctx.postEventIfCurrent(epoch_comp, "ev.late"));

  // 3. 复合父状态世代号在子状态切换 comp/c1 -> comp/c2 期间保持有效，退出 comp 后失效
  ASSERT_EQ(sm->reset(), ErrorCode::Ok);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  // 当前活跃复合父状态执行世代号
  const ExecutionEpoch active_comp_ep = epoch_comp;
  ASSERT_EQ(sm->postEvent("ev.to_c2"), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "comp/c2");
  EXPECT_TRUE(
      captured_comp_ctx.postEventIfCurrent(active_comp_ep, "ev.parent_alive"));
  sm->processEvents();

  ASSERT_EQ(sm->switchTask("outside"), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "outside");
  EXPECT_FALSE(
      captured_comp_ctx.postEventIfCurrent(active_comp_ep, "ev.parent_dead"));
}

// 验证多线程并发投递事件、异步切任务、读写黑板与驱动引擎时的并发安全性
TEST(PreemptionQueueTest, ConcurrentMultiThreadedStress) {
  // 配置较大队列以承载高并发投递
  StateMachineOptions opts;
  opts.max_event_queue_size = 512;

  // 装配包含多任务节点及急停节点的状态机
  StateMachineBuilder builder(opts);
  builder
      .addLambdaState("task_a",
                      [](LambdaState& s) {
                        s.onUpdate([](StateContext& ctx, Duration) {
                          // 当前累计周期更新计数
                          const int count =
                              ctx.blackboard().getOr<int>("ticks", 0);
                          ctx.blackboard().set<int>("ticks", count + 1);
                          return UpdateResult::Idle;
                        });
                      })
      .addLambdaState("task_b", [](LambdaState&) {})
      .addLambdaState("task_c", [](LambdaState&) {})
      .addLambdaState("estop", [](LambdaState&) {})
      .setInitialState("task_a")
      .addTransition("task_a", "ev.next", "task_b")
      .addTransition("task_b", "ev.next", "task_c")
      .addTransition("task_c", "ev.next", "task_a")
      .addGlobalTransition("ev.estop", "estop");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 控制驱动线程停止退出的原子标志
  std::atomic<bool> stop_driver{false};
  // 驱动线程：持续运行 tick 循环
  std::thread driver_thread([&sm, &stop_driver]() {
    while (!stop_driver.load(std::memory_order_acquire)) {
      sm->tick();
      std::this_thread::yield();
    }
    sm->tick();
  });

  // 启动 4 个并发工作线程执行投递事件、查询状态、读写黑板与异步切任务
  constexpr std::size_t worker_count = 4;
  std::vector<std::vector<std::future<ErrorCode>>> thread_futures(worker_count);
  std::vector<std::thread> workers;
  workers.reserve(worker_count);
  for (std::size_t t = 0; t < worker_count; ++t) {
    workers.emplace_back([&, t]() {
      for (int i = 0; i < 80; ++i) {
        sm->postEvent("ev.next", (i % 4 == 0) ? EventPriority::High
                                              : EventPriority::Normal);
        // 当前活跃叶子状态快照
        const StateId leaf = sm->currentLeafState();
        EXPECT_FALSE(leaf.empty());
        const std::vector<StateId> path = sm->activeStatePath();
        EXPECT_FALSE(path.empty());
        sm->blackboard()->set<int>("worker_" + std::to_string(t), i);
        if (i % 10 == 0) {
          // 交替切换的目标状态标识
          const StateId target = (i % 20 == 0) ? "task_b" : "task_c";
          thread_futures[t].push_back(
              sm->switchTaskAsync(target, PreemptPolicy::Graceful));
        }
      }
    });
  }

  for (std::size_t t = 0; t < worker_count; ++t) {
    workers[t].join();
  }

  // 触发一次紧急停止后通知驱动线程结束，并调用 stop() 结算所有残留任务
  sm->postEvent("ev.estop", EventPriority::Critical);
  stop_driver.store(true, std::memory_order_release);
  driver_thread.join();
  EXPECT_EQ(sm->stop(), ErrorCode::Ok);

  // 验证所有并发发起的异步任务切换回执均已就绪且未触发 broken_promise
  for (std::size_t t = 0; t < worker_count; ++t) {
    for (std::size_t f = 0; f < thread_futures[t].size(); ++f) {
      ASSERT_EQ(
          thread_futures[t][f].wait_for(std::chrono::milliseconds(100)),
          std::future_status::ready);
      // 异步切换任务返回的最终错误码
      const ErrorCode code = thread_futures[t][f].get();
      EXPECT_TRUE(code == ErrorCode::Ok || code == ErrorCode::NotStarted ||
                  code == ErrorCode::QueueFull ||
                  code == ErrorCode::PreemptRejected);
    }
  }
}

// 验证在 onPreemptRequested 与 onPreemptUpdate 回调中重入 stop/reset 不会进入抢占微阶段或目标状态
TEST(PreemptionQueueTest, ReentrantStopInPreemptCallbacksSettlesNotStarted) {
  // 1. onPreemptRequested 返回 AsyncCleanup 同时重入调用 stop()
  {
    // 指向状态机实例的裸指针，供抢占响应回调重入调用
    StateMachine* raw_sm = nullptr;
    // 记录源状态退出回调次数
    int a_exit_count = 0;
    // 记录目标状态进入回调次数
    int b_enter_count = 0;
    // 记录异步清理更新回调次数
    int preempt_update_count = 0;
    // 记录重入调用 stop() 的返回码
    ErrorCode stop_rc = ErrorCode::InternalError;

    // 装配抢占请求阶段触发 stop() 的测试状态机
    StateMachineBuilder builder;
    builder
        .addLambdaState(
            "a",
            [&](LambdaState& s) {
              s.onPreemptRequested([&](StateContext&, const std::string&) {
                 if (raw_sm != nullptr) {
                   stop_rc = raw_sm->stop();
                 }
                 return PreemptAck::AsyncCleanup;
               })
                  .onPreemptUpdate([&](StateContext&, Duration) {
                    ++preempt_update_count;
                    return PreemptCleanupStatus::InProgress;
                  })
                  .onExit([&](StateContext&) { ++a_exit_count; });
            })
        .addLambdaState("b",
                        [&](LambdaState& s) {
                          s.onEnter([&](StateContext&) { ++b_enter_count; });
                        })
        .setInitialState("a");

    // 构建并启动状态机
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    raw_sm = sm.get();
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    // 发起异步切换并在 tick() 调度后校验抢占未激活且 future 结算为 NotStarted
    std::future<ErrorCode> fut =
        sm->switchTaskAsync("b", PreemptPolicy::Graceful, nullptr, "halt");
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);

    EXPECT_EQ(stop_rc, ErrorCode::Ok);
    EXPECT_FALSE(sm->isRunning());
    EXPECT_FALSE(sm->isPreempting());
    EXPECT_TRUE(sm->activeStatePath().empty());
    EXPECT_EQ(a_exit_count, 1);
    EXPECT_EQ(b_enter_count, 0);
    EXPECT_EQ(preempt_update_count, 0);
    ASSERT_EQ(fut.wait_for(std::chrono::seconds(0)),
              std::future_status::ready);
    EXPECT_EQ(fut.get(), ErrorCode::NotStarted);
  }

  // 2. onPreemptUpdate 异步清理期间重入调用 stop() 不得继续执行阶段二进入目标状态
  {
    // 指向状态机实例的裸指针，供异步清理回调重入调用
    StateMachine* raw_sm = nullptr;
    // 记录源状态退出回调次数
    int a_exit_count = 0;
    // 记录目标状态进入回调次数
    int b_enter_count = 0;
    // 记录观测到的状态转移次数
    int transition_count = 0;
    // 记录重入调用 stop() 的返回码
    ErrorCode stop_rc = ErrorCode::InternalError;

    // 统计转移成功通知次数的轻量观测器
    class TransitionCounterObserver : public IStateMachineObserver {
     public:
      // 构造转移计数观测器
      explicit TransitionCounterObserver(int* cnt) : cnt_(cnt) {}

      // 累加转移通知次数
      void onTransition(const TransitionRecord&) override { ++(*cnt_); }

     private:
      // 外部计数器指针
      int* cnt_{nullptr};
    };

    // 装配异步清理期间触发 stop() 的测试状态机
    StateMachineBuilder builder;
    builder
        .addLambdaState(
            "a",
            [&](LambdaState& s) {
              s.onPreemptRequested([](StateContext&, const std::string&) {
                 return PreemptAck::AsyncCleanup;
               })
                  .onPreemptUpdate([&](StateContext&, Duration) {
                    if (raw_sm != nullptr) {
                      stop_rc = raw_sm->stop();
                    }
                    return PreemptCleanupStatus::CleanedUp;
                  })
                  .onExit([&](StateContext&) { ++a_exit_count; });
            })
        .addLambdaState("b",
                        [&](LambdaState& s) {
                          s.onEnter([&](StateContext&) { ++b_enter_count; });
                        })
        .addObserver(std::make_shared<TransitionCounterObserver>(
            &transition_count))
        .setInitialState("a");

    // 构建并启动状态机
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    raw_sm = sm.get();
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    // 先消费 switchTask 命令进入 PendingPreempt，再调用 tick() 触发 onPreemptUpdate
    std::future<ErrorCode> fut =
        sm->switchTaskAsync("b", PreemptPolicy::Graceful, nullptr, "halt");
    ASSERT_EQ(sm->processEvents(), static_cast<std::size_t>(1));
    EXPECT_TRUE(sm->isPreempting());

    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(stop_rc, ErrorCode::Ok);
    EXPECT_FALSE(sm->isRunning());
    EXPECT_FALSE(sm->isPreempting());
    EXPECT_TRUE(sm->activeStatePath().empty());
    EXPECT_EQ(a_exit_count, 1);
    EXPECT_EQ(b_enter_count, 0);
    EXPECT_EQ(transition_count, 0);
    ASSERT_EQ(fut.wait_for(std::chrono::seconds(0)),
              std::future_status::ready);
    EXPECT_EQ(fut.get(), ErrorCode::NotStarted);
  }

  // 3. onPreemptUpdate 异步清理期间重入调用 reset() 同样应安全清理并结算为 NotStarted
  {
    // 指向状态机实例的裸指针，供异步清理回调重入重置
    StateMachine* raw_sm = nullptr;
    // 记录源状态退出回调次数
    int a_exit_count = 0;
    // 记录目标状态进入回调次数
    int b_enter_count = 0;
    // 记录重入调用 reset() 的返回码
    ErrorCode reset_rc = ErrorCode::InternalError;

    // 装配异步清理期间触发 reset() 的测试状态机
    StateMachineBuilder builder;
    builder
        .addLambdaState(
            "a",
            [&](LambdaState& s) {
              s.onPreemptRequested([](StateContext&, const std::string&) {
                 return PreemptAck::AsyncCleanup;
               })
                  .onPreemptUpdate([&](StateContext&, Duration) {
                    if (raw_sm != nullptr) {
                      reset_rc = raw_sm->reset();
                    }
                    return PreemptCleanupStatus::CleanedUp;
                  })
                  .onExit([&](StateContext&) { ++a_exit_count; });
            })
        .addLambdaState("b",
                        [&](LambdaState& s) {
                          s.onEnter([&](StateContext&) { ++b_enter_count; });
                        })
        .setInitialState("a");

    // 构建并启动状态机
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    raw_sm = sm.get();
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    std::future<ErrorCode> fut =
        sm->switchTaskAsync("b", PreemptPolicy::Graceful, nullptr, "reset");
    ASSERT_EQ(sm->processEvents(), static_cast<std::size_t>(1));
    EXPECT_TRUE(sm->isPreempting());

    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(reset_rc, ErrorCode::Ok);
    EXPECT_FALSE(sm->isRunning());
    EXPECT_FALSE(sm->isPreempting());
    EXPECT_TRUE(sm->activeStatePath().empty());
    EXPECT_EQ(a_exit_count, 1);
    EXPECT_EQ(b_enter_count, 0);
    ASSERT_EQ(fut.wait_for(std::chrono::seconds(0)),
              std::future_status::ready);
    EXPECT_EQ(fut.get(), ErrorCode::NotStarted);
  }
}

// 验证 PreemptCleanupStatus::Failed 分支触发 onError、完成阶段二切换并结算 future 为 Ok
TEST(PreemptionQueueTest, PreemptCleanupFailedCompletesTransitionAndNotifiesError) {
  // 共享观测器，用于捕获 InternalError 错误通知
  std::shared_ptr<PreemptTimeoutObserver> obs =
      std::make_shared<PreemptTimeoutObserver>();
  // 记录清理更新回调执行次数
  int cleanup_calls = 0;
  // 标记原状态是否已退出
  bool nav_exited = false;
  // 标记目标状态是否已进入
  bool dock_entered = false;

  // 装配第二次清理返回 Failed 的状态机
  StateMachineBuilder builder;
  builder
      .addLambdaState(
          "nav",
          [&](LambdaState& s) {
            s.onPreemptRequested([](StateContext&, const std::string&) {
               return PreemptAck::AsyncCleanup;
             })
                .onPreemptUpdate([&cleanup_calls](StateContext&, Duration) {
                  ++cleanup_calls;
                  return (cleanup_calls == 1)
                             ? PreemptCleanupStatus::InProgress
                             : PreemptCleanupStatus::Failed;
                })
                .onExit([&nav_exited](StateContext&) { nav_exited = true; });
          })
      .addLambdaState("dock",
                      [&dock_entered](LambdaState& s) {
                        s.onEnter(
                            [&dock_entered](StateContext&) { dock_entered = true; });
                      })
      .addObserver(obs)
      .setInitialState("nav");

  // 构建并启动状态机
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 发起异步切换
  std::future<ErrorCode> fut =
      sm->switchTaskAsync("dock", PreemptPolicy::Graceful, nullptr, "fail_test");

  // 第 1 次 tick 返回 InProgress，停留在 PendingPreempt 且无错误通知
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_TRUE(sm->isPreempting());
  EXPECT_TRUE(obs->error_records.empty());
  EXPECT_EQ(fut.wait_for(std::chrono::milliseconds(0)),
            std::future_status::timeout);

  // 第 2 次 tick 返回 Failed，通知 InternalError、完成切换并将 future 结算为 Ok
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_FALSE(sm->isPreempting());
  EXPECT_TRUE(nav_exited);
  EXPECT_TRUE(dock_entered);
  EXPECT_EQ(sm->currentLeafState(), "dock");
  ASSERT_EQ(obs->error_records.size(), static_cast<std::size_t>(1));
  EXPECT_EQ(obs->error_records[0].first, ErrorCode::InternalError);
  ASSERT_EQ(fut.wait_for(std::chrono::milliseconds(0)),
            std::future_status::ready);
  EXPECT_EQ(fut.get(), ErrorCode::Ok);
}

// 验证 ForceImmediate 策略的 switchTaskAsync 覆盖活动 PendingPreempt 的回执结算顺序
TEST(PreemptionQueueTest, ForceImmediateSwitchOverridesPendingPreemptFuture) {
  // 永不主动完成清理的导航状态实例
  std::shared_ptr<AsyncCleanupState> nav =
      std::make_shared<AsyncCleanupState>("nav");
  nav->cleanup_steps_needed = -1;
  // 标记原目标 dock 是否被进入
  bool dock_entered = false;
  // 标记强切目标 estop 是否被进入
  bool estop_entered = false;

  // 装配支持优雅切换与急停强切的状态机
  StateMachineBuilder builder;
  builder.addState(nav)
      .addLambdaState("dock",
                      [&dock_entered](LambdaState& s) {
                        s.onEnter(
                            [&dock_entered](StateContext&) { dock_entered = true; });
                      })
      .addLambdaState("estop",
                      [&estop_entered](LambdaState& s) {
                        s.onEnter([&estop_entered](StateContext&) {
                          estop_entered = true;
                        });
                      })
      .setInitialState("nav");

  // 构建并启动状态机
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 先发起 Graceful 切换进入 PendingPreempt
  std::future<ErrorCode> old_fut = sm->switchTaskAsync(
      "dock", PreemptPolicy::Graceful, nullptr, "graceful_dock");
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_TRUE(sm->isPreempting());
  EXPECT_EQ(old_fut.wait_for(std::chrono::milliseconds(0)),
            std::future_status::timeout);

  // 清理尚未结束时以 ForceImmediate 覆盖切换：旧回执得 PreemptRejected，新回执得 Ok
  std::future<ErrorCode> force_fut = sm->switchTaskAsync(
      "estop", PreemptPolicy::ForceImmediate, nullptr, "force_estop");
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);

  EXPECT_FALSE(sm->isPreempting());
  EXPECT_TRUE(nav->exited);
  EXPECT_FALSE(dock_entered);
  EXPECT_TRUE(estop_entered);
  EXPECT_EQ(sm->currentLeafState(), "estop");
  ASSERT_EQ(old_fut.wait_for(std::chrono::milliseconds(0)),
            std::future_status::ready);
  EXPECT_EQ(old_fut.get(), ErrorCode::PreemptRejected);
  ASSERT_EQ(force_fut.wait_for(std::chrono::milliseconds(0)),
            std::future_status::ready);
  EXPECT_EQ(force_fut.get(), ErrorCode::Ok);
}

// 验证 reset() 与 StateMachine 析构均能将队列中及挂起中的异步切换回执结算为 NotStarted
TEST(PreemptionQueueTest, ResetAndDestructionSettleQueuedAndPendingFutures) {
  // 1. reset() 同时结算 PendingPreempt 与队列中等待调度的 switchTaskAsync 回执
  {
    // 永不主动完成清理的导航状态实例
    std::shared_ptr<AsyncCleanupState> nav =
        std::make_shared<AsyncCleanupState>("nav");
    nav->cleanup_steps_needed = -1;

    // 装配包含三个任务的测试状态机
    StateMachineBuilder builder;
    builder.addState(nav)
        .addLambdaState("dock", [](LambdaState&) {})
        .addLambdaState("charge", [](LambdaState&) {})
        .setInitialState("nav");

    // 构建并启动状态机
    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    // 发起第一个切换进入 PendingPreempt 微阶段
    std::future<ErrorCode> pending_fut =
        sm->switchTaskAsync("dock", PreemptPolicy::Graceful);
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_TRUE(sm->isPreempting());

    // 在 PendingPreempt 期间入队的非 Critical 任务切换将滞留在队列中
    std::future<ErrorCode> queued_fut =
        sm->switchTaskAsync("charge", PreemptPolicy::Graceful);

    ASSERT_EQ(sm->reset(), ErrorCode::Ok);
    EXPECT_FALSE(sm->isRunning());
    EXPECT_FALSE(sm->isPreempting());

    ASSERT_EQ(pending_fut.wait_for(std::chrono::seconds(0)),
              std::future_status::ready);
    ASSERT_EQ(queued_fut.wait_for(std::chrono::seconds(0)),
              std::future_status::ready);
    EXPECT_NO_THROW(EXPECT_EQ(pending_fut.get(), ErrorCode::NotStarted));
    EXPECT_NO_THROW(EXPECT_EQ(queued_fut.get(), ErrorCode::NotStarted));
  }

  // 2. ~StateMachine() 析构时同时结算 PendingPreempt 与队列中的异步回执，绝不抛出 broken_promise
  {
    // 保存挂起中任务切换的异步回执
    std::future<ErrorCode> pending_fut;
    // 保存队列中等待调度任务切换的异步回执
    std::future<ErrorCode> queued_fut;

    {
      // 永不主动完成清理的导航状态实例
      std::shared_ptr<AsyncCleanupState> nav =
          std::make_shared<AsyncCleanupState>("nav");
      nav->cleanup_steps_needed = -1;

      // 装配将在作用域结束时析构的状态机
      StateMachineBuilder builder;
      builder.addState(nav)
          .addLambdaState("dock", [](LambdaState&) {})
          .addLambdaState("charge", [](LambdaState&) {})
          .setInitialState("nav");

      // 构建并启动状态机
      std::unique_ptr<StateMachine> sm = builder.build();
      ASSERT_NE(sm, nullptr);
      ASSERT_EQ(sm->start(), ErrorCode::Ok);

      pending_fut = sm->switchTaskAsync("dock", PreemptPolicy::Graceful);
      ASSERT_EQ(sm->tick(), ErrorCode::Ok);
      EXPECT_TRUE(sm->isPreempting());

      queued_fut = sm->switchTaskAsync("charge", PreemptPolicy::Graceful);
    }

    ASSERT_EQ(pending_fut.wait_for(std::chrono::seconds(0)),
              std::future_status::ready);
    ASSERT_EQ(queued_fut.wait_for(std::chrono::seconds(0)),
              std::future_status::ready);
    EXPECT_NO_THROW(EXPECT_EQ(pending_fut.get(), ErrorCode::NotStarted));
    EXPECT_NO_THROW(EXPECT_EQ(queued_fut.get(), ErrorCode::NotStarted));
  }
}

// 验证移动语义、时钟回跳、队列异常分支、抢占期急停内部转移与回调重入停止结算
TEST(PreemptionQueueTest, MoveClockJumpQueueErrorsAndCallbackStopReentrancy) {
  // 1. 移动构造/移动赋值、已移动对象安全兜底、时钟回跳与队列错误分支
  {
    // 模拟时钟实例
    std::shared_ptr<MockClock> clock =
        std::make_shared<MockClock>(TimePoint(std::chrono::seconds(100)));
    // 共享观测器，记录错误通知
    std::shared_ptr<PreemptTimeoutObserver> obs =
        std::make_shared<PreemptTimeoutObserver>();

    StateMachineOptions opts;
    opts.name = "move_sm";
    opts.clock = clock;
    opts.max_event_queue_size = 2;

    StateMachineBuilder builder(opts);
    builder
        .addLambdaState("a",
                        [](LambdaState& s) {
                          s.onPreemptRequested(
                               [](StateContext&, const std::string&) {
                                 return PreemptAck::AsyncCleanup;
                               })
                              .onPreemptUpdate([](StateContext&, Duration) {
                                return PreemptCleanupStatus::InProgress;
                              });
                        },
                        builtin::kRootStateId,
                        StateConfig(std::chrono::milliseconds(50),
                                    std::chrono::milliseconds(100)))
        .addLambdaState("b", [](LambdaState&) {})
        .addObserver(obs)
        .setInitialState("a")
        .onTimeout("a", "b");

    std::unique_ptr<StateMachine> sm1 = builder.build();
    std::unique_ptr<StateMachine> sm_extra = builder.build();
    ASSERT_NE(sm1, nullptr);
    ASSERT_NE(sm_extra, nullptr);

    StateMachine sm_moved(std::move(*sm1));
    StateMachine sm_active(std::move(sm_moved));
    sm_active = std::move(*sm_extra);
    EXPECT_EQ(sm_active.name(), "move_sm");

    // 验证已移动离开对象的兜底安全返回值
    EXPECT_FALSE(sm_moved.isRunning());
    EXPECT_FALSE(sm_moved.isPreempting());
    EXPECT_TRUE(sm_moved.name().empty());
    EXPECT_TRUE(sm_moved.currentState().empty());
    EXPECT_TRUE(sm_moved.activeStatePath().empty());
    EXPECT_EQ(sm_moved.timeInState(), Duration::zero());
    EXPECT_EQ(sm_moved.blackboard(), nullptr);
    EXPECT_TRUE(sm_moved.availableEvents().empty());
    EXPECT_TRUE(sm_moved.registeredStates().empty());
    EXPECT_EQ(sm_moved.start(), ErrorCode::NotStarted);
    EXPECT_EQ(sm_moved.stop(), ErrorCode::NotStarted);
    EXPECT_EQ(sm_moved.reset(), ErrorCode::NotStarted);
    EXPECT_EQ(sm_moved.postEvent("ev"), ErrorCode::NotStarted);
    EXPECT_FALSE(sm_moved.postEventIfCurrent(1, "ev"));
    EXPECT_EQ(sm_moved.switchTask("b"), ErrorCode::NotStarted);
    EXPECT_EQ(sm_moved.switchTaskAsync("b").get(), ErrorCode::NotStarted);
    EXPECT_EQ(sm_moved.tick(), ErrorCode::NotStarted);
    EXPECT_EQ(sm_moved.processEvents(), static_cast<std::size_t>(0));

    // 未启动状态下查询与 switchTaskAsync
    EXPECT_EQ(sm_active.timeInState(), Duration::zero());
    EXPECT_TRUE(sm_active.availableEvents().empty());
    EXPECT_EQ(sm_active.switchTaskAsync("b").get(), ErrorCode::NotStarted);

    ASSERT_EQ(sm_active.start(), ErrorCode::Ok);
    EXPECT_FALSE(sm_active.postEventIfCurrent(0, "ev"));
    EXPECT_FALSE(sm_active.postEventIfCurrent(0, Event::make("ev")));

    // 越界优先级回退 Normal 与 ForceImmediate 挤出低优先级事件
    EXPECT_EQ(
        sm_active.postEvent("ev.bad_prio", static_cast<EventPriority>(99)),
        ErrorCode::Ok);
    EXPECT_EQ(sm_active.postEvent("ev.low", EventPriority::Low), ErrorCode::Ok);
    std::future<ErrorCode> f_force =
        sm_active.switchTaskAsync("b", PreemptPolicy::ForceImmediate);
    sm_active.processEvents();
    EXPECT_EQ(f_force.get(), ErrorCode::Ok);
    EXPECT_EQ(sm_active.currentLeafState(), "b");

    // 无效目标与 Critical 占满队列时 switchTaskAsync 返回 QueueFull
    EXPECT_EQ(sm_active.switchTaskAsync("").get(), ErrorCode::StateNotFound);
    EXPECT_EQ(sm_active.switchTaskAsync(builtin::kRootStateId).get(),
              ErrorCode::StateNotFound);
    EXPECT_EQ(sm_active.switchTaskAsync("ghost").get(),
              ErrorCode::StateNotFound);
    EXPECT_EQ(sm_active.postEvent("ev.c1", EventPriority::Critical),
              ErrorCode::Ok);
    EXPECT_EQ(sm_active.postEvent("ev.c2", EventPriority::Critical),
              ErrorCode::Ok);
    EXPECT_EQ(sm_active.switchTaskAsync("a", PreemptPolicy::Graceful).get(),
              ErrorCode::QueueFull);
    sm_active.processEvents();

    // 时钟回跳不得导致 PendingPreempt 提前超时
    ASSERT_EQ(sm_active.switchTask("a", PreemptPolicy::ForceImmediate),
              ErrorCode::Ok);
    sm_active.processEvents();
    ASSERT_EQ(sm_active.switchTask("b", PreemptPolicy::Graceful),
              ErrorCode::Ok);
    ASSERT_EQ(sm_active.tick(), ErrorCode::Ok);
    EXPECT_TRUE(sm_active.isPreempting());

    clock->setNow(TimePoint(std::chrono::seconds(10)));
    EXPECT_EQ(sm_active.timeInState(), Duration::zero());
    ASSERT_EQ(sm_active.tick(), ErrorCode::Ok);
    EXPECT_TRUE(sm_active.isPreempting());

    clock->setNow(TimePoint(std::chrono::seconds(100)) +
                  std::chrono::milliseconds(100));
    ASSERT_EQ(sm_active.tick(), ErrorCode::Ok);
    EXPECT_FALSE(sm_active.isPreempting());
    EXPECT_EQ(sm_active.currentLeafState(), "b");
  }

  // 2. PendingPreempt 期间 Critical Internal 转移保持抢占继续
  {
    // 记录内部动作是否观察到取消信号
    bool internal_saw_cancelled = false;
    StateMachineBuilder builder;
    builder
        .addLambdaState(
            "nav",
            [](LambdaState& s) {
              s.onPreemptRequested([](StateContext&, const std::string&) {
                 return PreemptAck::AsyncCleanup;
               })
                  .onPreemptUpdate([](StateContext&, Duration) {
                    return PreemptCleanupStatus::CleanedUp;
                  });
            })
        .addLambdaState("dock", [](LambdaState&) {})
        .setInitialState("nav")
        .addTransition(TransitionRule(
            "nav", "ev.crit_internal", "", TransitionKind::Internal, nullptr,
            [&internal_saw_cancelled](StateContext& ctx, const Event&) {
              internal_saw_cancelled = ctx.cancelToken().isCancelled();
            }));

    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    std::future<ErrorCode> fut =
        sm->switchTaskAsync("dock", PreemptPolicy::Graceful);
    ASSERT_EQ(sm->processEvents(), static_cast<std::size_t>(1));
    EXPECT_TRUE(sm->isPreempting());

    ASSERT_EQ(sm->postEvent("ev.crit_internal", EventPriority::Critical),
              ErrorCode::Ok);
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_TRUE(internal_saw_cancelled);
    EXPECT_FALSE(sm->isPreempting());
    EXPECT_EQ(sm->currentLeafState(), "dock");
    EXPECT_EQ(fut.get(), ErrorCode::Ok);
  }

  // 3. switchTask 被拦截器否决以及超时观测器中重入 stop() 结算 NotStarted
  {
    // 否决 switchTask 的测试拦截器
    class VetoSwitchInterceptor : public ITransitionInterceptor {
     public:
      // 拦截 kEventSwitchTask 命令
      InterceptDecision beforeTransition(const TransitionRule& rule,
                                         const StateContext&,
                                         const Event&) override {
        if (rule.event == builtin::kEventSwitchTask) {
          return InterceptDecision(false, "switch_blocked");
        }
        return InterceptDecision(true);
      }
    };

    StateMachineBuilder b_veto;
    b_veto.addLambdaState("a", [](LambdaState&) {})
        .addLambdaState("b", [](LambdaState&) {})
        .addInterceptor(std::make_shared<VetoSwitchInterceptor>())
        .setInitialState("a");
    std::unique_ptr<StateMachine> sm_veto = b_veto.build();
    ASSERT_NE(sm_veto, nullptr);
    ASSERT_EQ(sm_veto->start(), ErrorCode::Ok);
    std::future<ErrorCode> veto_fut = sm_veto->switchTaskAsync("b");
    sm_veto->processEvents();
    EXPECT_EQ(veto_fut.get(), ErrorCode::TransitionRejected);

    // 抢占超时通知回调内重入调用 stop()
    std::shared_ptr<MockClock> clk = std::make_shared<MockClock>();
    // 指向状态机实例的裸指针
    StateMachine* raw_sm = nullptr;
    // 在超时通知中触发停止的测试观测器
    class StopOnTimeoutObs : public IStateMachineObserver {
     public:
      // 构造超时停止观测器
      explicit StopOnTimeoutObs(StateMachine** sm_ptr) : sm_(sm_ptr) {}

      // 超时回调中重入停止状态机
      void onTimeout(const StateId&, Duration) override {
        if (*sm_ != nullptr) {
          (*sm_)->stop();
        }
      }

      // 状态机指针地址
      StateMachine** sm_;
    };

    StateMachineOptions opts;
    opts.clock = clk;
    StateMachineBuilder b_timeout_stop(opts);
    b_timeout_stop
        .addLambdaState(
            "a",
            [](LambdaState& s) {
              s.onPreemptRequested([](StateContext&, const std::string&) {
                 return PreemptAck::AsyncCleanup;
               })
                  .onPreemptUpdate([](StateContext&, Duration) {
                    return PreemptCleanupStatus::InProgress;
                  });
            },
            builtin::kRootStateId,
            StateConfig(Duration::zero(), std::chrono::milliseconds(50)))
        .addLambdaState("b", [](LambdaState&) {})
        .addObserver(std::make_shared<StopOnTimeoutObs>(&raw_sm))
        .setInitialState("a");
    std::unique_ptr<StateMachine> sm_tstop = b_timeout_stop.build();
    ASSERT_NE(sm_tstop, nullptr);
    raw_sm = sm_tstop.get();
    ASSERT_EQ(sm_tstop->start(), ErrorCode::Ok);
    std::future<ErrorCode> f_stop = sm_tstop->switchTaskAsync("b");
    ASSERT_EQ(sm_tstop->tick(), ErrorCode::Ok);
    clk->advance(std::chrono::milliseconds(50));
    ASSERT_EQ(sm_tstop->tick(), ErrorCode::Ok);
    EXPECT_FALSE(sm_tstop->isRunning());
    EXPECT_EQ(f_stop.get(), ErrorCode::NotStarted);
  }
}

// 回归验证队列满时内部超时、完成与失败事件不锁存标志并报告 QueueFull 且在下周期重试成功（Bug 1）
TEST(PreemptionQueueTest, TimeoutAndCompletionRetryOnQueueFull) {
  // 1. 子状态与父状态同时超时且队列容量为 1：子超时占满队列后父超时不丢失、通知 QueueFull 并在下周期重试成功
  {
    std::shared_ptr<MockClock> clk = std::make_shared<MockClock>();
    std::shared_ptr<PreemptTimeoutObserver> obs =
        std::make_shared<PreemptTimeoutObserver>();

    StateMachineOptions opts;
    opts.clock = clk;
    opts.max_event_queue_size = 1;

    StateMachineBuilder builder(opts);
    builder
        .addCompositeState("comp", "comp/wait", HistoryMode::None,
                           builtin::kRootStateId,
                           StateConfig(std::chrono::milliseconds(50)))
        .addLambdaState("comp/wait", [](LambdaState&) {}, "comp",
                        StateConfig(std::chrono::milliseconds(50)))
        .addLambdaState("comp/sub_done", [](LambdaState&) {}, "comp")
        .addLambdaState("parent_done", [](LambdaState&) {})
        .addObserver(obs)
        .setInitialState("comp")
        .onTimeout("comp/wait", "comp/sub_done")
        .onTimeout("comp", "parent_done");

    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    clk->advance(std::chrono::milliseconds(50));
    // 第 1 次 tick：comp/wait 超时占满容量为 1 的队列，comp 超时入队遇到 QueueFull 并触发错误通知
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "comp/sub_done");
    ASSERT_FALSE(obs->error_records.empty());
    EXPECT_EQ(obs->error_records[0].first, ErrorCode::QueueFull);
    // 确保未对失败的父超时重复发送 onTimeout 通知
    EXPECT_EQ(obs->timeout_states.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(obs->timeout_states[0], "comp/wait");

    // 第 2 次 tick：队列已排空，未锁存超时的父状态 comp 重试超时并成功转移到 parent_done
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "parent_done");
    EXPECT_EQ(obs->timeout_states.size(), static_cast<std::size_t>(2));
    EXPECT_EQ(obs->timeout_states[1], "comp");
  }

  // 2. onTimeout 自身向满队列投递噪声事件时，内置超时事件已先安全入队而不被丢失
  {
    std::shared_ptr<MockClock> clk = std::make_shared<MockClock>();
    // 在 onTimeout 中试图填满队列的观测器
    class FloodInTimeoutObserver : public IStateMachineObserver {
     public:
      // 构造噪声注入观测器
      explicit FloodInTimeoutObserver(StateMachine** sm_ptr) : sm_(sm_ptr) {}

      // 收到超时通知后立即投递两个普通事件
      void onTimeout(const StateId&, Duration) override {
        if (*sm_ != nullptr) {
          (void)(*sm_)->postEvent("ev.noise1");
          (void)(*sm_)->postEvent("ev.noise2");
        }
      }

      // 状态机指针地址
      StateMachine** sm_;
    };

    // 指向状态机实例的裸指针
    StateMachine* raw_sm = nullptr;
    StateMachineOptions opts;
    opts.clock = clk;
    opts.max_event_queue_size = 2;

    StateMachineBuilder builder(opts);
    builder
        .addLambdaState("wait", [](LambdaState&) {}, builtin::kRootStateId,
                        StateConfig(std::chrono::milliseconds(50)))
        .addLambdaState("done", [](LambdaState&) {})
        .addObserver(std::make_shared<FloodInTimeoutObserver>(&raw_sm))
        .setInitialState("wait")
        .onTimeout("wait", "done");

    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    raw_sm = sm.get();
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    clk->advance(std::chrono::milliseconds(50));
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "done");
  }

  // 3. onUpdate 填满队列同时返回 Succeeded/Failed 时报告 QueueFull 并在下周期重试完成
  {
    std::shared_ptr<PreemptTimeoutObserver> obs =
        std::make_shared<PreemptTimeoutObserver>();
    // 控制是否在前一次周期中故意填满队列
    bool flood_once = true;

    StateMachineOptions opts;
    opts.max_event_queue_size = 2;
    StateMachineBuilder builder(opts);
    builder
        .addLambdaState("work",
                        [&flood_once](LambdaState& s) {
                          s.onUpdate([&flood_once](StateContext& ctx, Duration) {
                            if (flood_once) {
                              flood_once = false;
                              (void)ctx.postEvent("ev.n1");
                              (void)ctx.postEvent("ev.n2");
                            }
                            return UpdateResult::Succeeded;
                          });
                        })
        .addLambdaState("fail_work",
                        [](LambdaState& s) {
                          // 失败分支填满队列次数标记
                          static int fail_flood = 0;
                          s.onEnter([](StateContext&) { fail_flood = 0; });
                          s.onUpdate([](StateContext& ctx, Duration) {
                            if (fail_flood == 0) {
                              ++fail_flood;
                              (void)ctx.postEvent("ev.n1");
                              (void)ctx.postEvent("ev.n2");
                            }
                            return UpdateResult::Failed;
                          });
                        })
        .addLambdaState("done", [](LambdaState&) {})
        .addLambdaState("err_done", [](LambdaState&) {})
        .addObserver(obs)
        .setInitialState("work")
        .onDone("work", "done")
        .onFail("fail_work", "err_done");

    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    // 第 1 次 tick：work 返回 Succeeded 但队列满，通知 QueueFull 并保持在 work
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "work");
    ASSERT_EQ(obs->error_records.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(obs->error_records[0].first, ErrorCode::QueueFull);

    // 第 2 次 tick：队列已空，work 再次返回 Succeeded 并成功进入 done
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "done");

    // 切换至 fail_work 验证 Failed 分支同样报告 QueueFull 并重试成功
    ASSERT_EQ(sm->switchTask("fail_work"), ErrorCode::Ok);
    sm->processEvents();
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "fail_work");
    ASSERT_EQ(obs->error_records.size(), static_cast<std::size_t>(2));
    EXPECT_EQ(obs->error_records[1].first, ErrorCode::QueueFull);

    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "err_done");
  }
}

// 回归验证同一 tick 中 ForceImmediate 或 Critical 急停覆盖后，早先排队的非 Critical switchTask 不得覆盖急停状态（Bug 2）
TEST(PreemptionQueueTest,
     ForceImmediateAndCriticalOverrideRejectStaleQueuedSwitches) {
  // 1. PendingPreempt 期间先入队 Graceful(charge)，再入队 ForceImmediate(estop)（estop 默认可抢占）
  {
    std::shared_ptr<AsyncCleanupState> nav =
        std::make_shared<AsyncCleanupState>("nav");
    nav->cleanup_steps_needed = -1;

    StateMachineBuilder builder;
    builder.addState(nav)
        .addLambdaState("dock", [](LambdaState&) {})
        .addLambdaState("charge", [](LambdaState&) {})
        .addLambdaState("estop", [](LambdaState&) {})
        .setInitialState("nav");

    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    std::future<ErrorCode> f_dock =
        sm->switchTaskAsync("dock", PreemptPolicy::Graceful);
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_TRUE(sm->isPreempting());

    // 先排队普通优先级 Graceful 切换，后提交 ForceImmediate 强切至 estop
    std::future<ErrorCode> f_grace =
        sm->switchTaskAsync("charge", PreemptPolicy::Graceful);
    std::future<ErrorCode> f_force =
        sm->switchTaskAsync("estop", PreemptPolicy::ForceImmediate);

    // 单次 tick 后必须稳态停留在 estop，旧切换与旧抢占均被拒绝为 PreemptRejected
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_FALSE(sm->isPreempting());
    EXPECT_EQ(sm->currentLeafState(), "estop");
    EXPECT_EQ(f_force.get(), ErrorCode::Ok);
    EXPECT_EQ(f_dock.get(), ErrorCode::PreemptRejected);
    EXPECT_EQ(f_grace.get(), ErrorCode::PreemptRejected);

    // 后续再 tick 也不得被旧排队切换冲掉急停态
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "estop");

    // 在急停之后新提交的切换命令应正常受理（验证仅淘汰早于强切的旧切换）
    EXPECT_EQ(sm->switchTask("charge", PreemptPolicy::Graceful), ErrorCode::Ok);
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_EQ(sm->currentLeafState(), "charge");
  }

  // 2. PendingPreempt 期间先入队 Graceful(charge)，再投递 Critical ev.estop 全局转移（estop 可抢占）
  {
    std::shared_ptr<AsyncCleanupState> nav =
        std::make_shared<AsyncCleanupState>("nav");
    nav->cleanup_steps_needed = -1;

    StateMachineBuilder builder;
    builder.addState(nav)
        .addLambdaState("dock", [](LambdaState&) {})
        .addLambdaState("charge", [](LambdaState&) {})
        .addLambdaState("estop", [](LambdaState&) {})
        .setInitialState("nav")
        .addGlobalTransition("ev.estop", "estop");

    std::unique_ptr<StateMachine> sm = builder.build();
    ASSERT_NE(sm, nullptr);
    ASSERT_EQ(sm->start(), ErrorCode::Ok);

    std::future<ErrorCode> f_dock =
        sm->switchTaskAsync("dock", PreemptPolicy::Graceful);
    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_TRUE(sm->isPreempting());

    std::future<ErrorCode> f_grace =
        sm->switchTaskAsync("charge", PreemptPolicy::Graceful);
    ASSERT_EQ(sm->postEvent("ev.estop", EventPriority::Critical),
              ErrorCode::Ok);

    ASSERT_EQ(sm->tick(), ErrorCode::Ok);
    EXPECT_FALSE(sm->isPreempting());
    EXPECT_EQ(sm->currentLeafState(), "estop");
    EXPECT_EQ(f_dock.get(), ErrorCode::PreemptRejected);
    EXPECT_EQ(f_grace.get(), ErrorCode::PreemptRejected);
  }
}

}  // 结束匿名命名空间
}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
