#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <fstream>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "core_e2e_fixtures.hpp"
#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/clock.hpp"
#include "easy_sm/core/hooks.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/logger.hpp"
#include "easy_sm/core/state.hpp"
#include "easy_sm/core/state_machine.hpp"
#include "easy_sm/core/task_registry.hpp"
#include "easy_sm/core/transition.hpp"
#include "easy_sm/core/types.hpp"
#include "easy_sm/core/visualizer.hpp"

namespace {

using namespace easy_sm::core;
using namespace easy_sm_e2e;

// 自定义二维航点结构体，用于序列化跨特征组合测试
struct PairwiseWaypoint2D {
  // 横坐标数值
  double x{0.0};

  // 纵坐标数值
  double y{0.0};
};

// 验证深历史恢复与黑板局部作用域隔离、全局写入及订阅协同（用例 E2E-T3-01）
TEST(Tier3_CorePairwise, E2E_T3_01_DeepHistoryAndScopedBlackboard) {
  // 根黑板订阅触发次数
  std::atomic<int> sub_hits{0};
  // 根黑板共享指针
  std::shared_ptr<Blackboard> root_bb = Blackboard::createRoot();
  root_bb->subscribe("mission_progress",
                     [&sub_hits](const std::string&) { sub_hits.fetch_add(1); });

  // 在 charging 中探查局部变量与全局变量结果
  bool charging_saw_local = true;
  bool charging_saw_global = false;
  int charging_global_val = 0;

  // 在恢复进入 patrol/moving 时探查局部变量与全局变量结果
  int patrol_enter_count = 0;
  bool restored_saw_old_local = true;
  bool restored_saw_global = false;
  int restored_global_val = 0;

  // 局部黑板隔离配置
  StateConfig iso_cfg;
  iso_cfg.isolate_local_blackboard = true;

  // 状态机配置选项
  StateMachineOptions opts;
  opts.blackboard = root_bb;

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addCompositeState("patrol", "patrol/moving", HistoryMode::Deep,
                         builtin::kRootStateId, iso_cfg)
      .addLambdaState(
          "patrol/moving",
          [&](LambdaState& s) {
            s.onEnter([&](StateContext& ctx) {
              ++patrol_enter_count;
              if (patrol_enter_count == 2) {
                int tmp = 0;
                restored_saw_old_local =
                    ctx.localBlackboard().tryGet<int>("local_retry", tmp);
                restored_saw_global = ctx.blackboard().tryGet<int>(
                    "mission_progress", restored_global_val);
              }
            });
            s.onUpdate([](StateContext& ctx, Duration) {
              ctx.localBlackboard().set<int>("local_retry", 3);
              ctx.blackboard().setGlobal<int>("mission_progress", 42);
              return UpdateResult::Running;
            });
          },
          "patrol", iso_cfg)
      .addLambdaState("patrol/inspect", [](LambdaState&) {}, "patrol", iso_cfg)
      .addLambdaState(
          "charging",
          [&](LambdaState& s) {
            s.onEnter([&](StateContext& ctx) {
              int tmp = 0;
              charging_saw_local =
                  ctx.localBlackboard().tryGet<int>("local_retry", tmp);
              charging_saw_global = ctx.blackboard().tryGet<int>(
                  "mission_progress", charging_global_val);
            });
          })
      .setInitialState("idle")
      .addTransition("idle", "ev.start", "patrol")
      .onDone("patrol/moving", "patrol/inspect")
      .addTransition("patrol", "ev.low_battery", "charging")
      .addTransition("charging", "ev.charged", "patrol");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_EQ(sm->postEvent("ev.start"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->activeStatePath(),
            (std::vector<StateId>{"root", "patrol", "patrol/moving"}));
  EXPECT_EQ(sub_hits.load(), 1);

  ASSERT_EQ(sm->postEvent("ev.low_battery"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "charging");
  EXPECT_FALSE(charging_saw_local);
  EXPECT_TRUE(charging_saw_global);
  EXPECT_EQ(charging_global_val, 42);

  ASSERT_EQ(sm->postEvent("ev.charged"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "patrol/moving");
  EXPECT_EQ(patrol_enter_count, 2);
  EXPECT_FALSE(restored_saw_old_local);
  EXPECT_TRUE(restored_saw_global);
  EXPECT_EQ(restored_global_val, 42);
}

// 验证 Local、Internal、External 自转移与 UpdateResult 自动流转组合（用例 E2E-T3-02）
TEST(Tier3_CorePairwise, E2E_T3_02_HsmKindsAndAutoDispatch) {
  // 复合状态与子状态进入退出计数
  int mission_enter = 0;
  int mission_exit = 0;
  int p2_enter = 0;
  int p2_exit = 0;
  int p2_updates = 0;
  ExecutionEpoch p2_epoch_before = 0;
  ExecutionEpoch p2_epoch_after_int = 0;
  ExecutionEpoch p2_epoch_after_ext = 0;
  int internal_action_cnt = 0;

  // 记录复合状态进入退出次数的自定义复合状态类
  class TrackedMission : public CompositeState {
   public:
    // 构造函数绑定进入退出计数器引用
    TrackedMission(StateId id, StateId init_c, int& ent, int& ext)
        : CompositeState(std::move(id), std::move(init_c)),
          ent_(ent),
          ext_(ext) {}
    // 进入回调
    void onEnter(StateContext&) override { ++ent_; }
    // 退出回调
    void onExit(StateContext&) override { ++ext_; }

   private:
    // 进入计数引用
    int& ent_;
    // 退出计数引用
    int& ext_;
  };

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder
      .addState(std::make_shared<TrackedMission>("mission", "mission/p1",
                                                 mission_enter, mission_exit))
      .addLambdaState("mission/p1",
                      [](LambdaState& s) {
                        s.onUpdate([](StateContext&, Duration) {
                          return UpdateResult::Succeeded;
                        });
                      },
                      "mission")
      .addLambdaState(
          "mission/p2",
          [&](LambdaState& s) {
            s.onEnter([&](StateContext& ctx) {
              ++p2_enter;
              p2_epoch_after_ext = ctx.epoch();
              if (p2_epoch_before == 0) {
                p2_epoch_before = ctx.epoch();
              }
              p2_epoch_after_int = ctx.epoch();
            });
            s.onUpdate([&](StateContext&, Duration) {
              ++p2_updates;
              return UpdateResult::Running;
            });
            s.onExit([&](StateContext&) { ++p2_exit; });
          },
          "mission")
      .setInitialState("mission")
      .onDone("mission/p1", "mission/p2")
      .addTransition(TransitionRule(
          "mission/p2", "ev.internal", "", TransitionKind::Internal, nullptr,
          [&](StateContext&, const Event&) { ++internal_action_cnt; }))
      .addTransition(TransitionRule("mission", "ev.local_p2", "mission/p2",
                                    TransitionKind::Local))
      .addTransition(TransitionRule("mission/p2", "ev.self_ext", "mission/p2",
                                    TransitionKind::External));

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 第 1 步：p1 在 tick 内返回 Succeeded 自动切换至 p2，本 tick 不运行 p2::onUpdate
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "mission/p2");
  EXPECT_EQ(mission_enter, 1);
  EXPECT_EQ(mission_exit, 0);
  EXPECT_EQ(p2_enter, 1);
  EXPECT_EQ(p2_updates, 0);

  // 第 2 步：Internal 转移只执行动作，不退出也不递增世代
  ASSERT_EQ(sm->postEvent("ev.internal"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(internal_action_cnt, 1);
  EXPECT_EQ(p2_enter, 1);
  EXPECT_EQ(p2_exit, 0);
  EXPECT_EQ(p2_epoch_after_int, p2_epoch_before);

  // 第 3 步：Local 转移从 mission 到 mission/p2，mission 不退出不重入
  ASSERT_EQ(sm->postEvent("ev.local_p2"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(mission_enter, 1);
  EXPECT_EQ(mission_exit, 0);
  EXPECT_EQ(p2_enter, 2);
  EXPECT_EQ(p2_exit, 1);

  // 第 4 步：External 自转移递增 p2 退出/进入与执行世代
  const ExecutionEpoch epoch_before_self = p2_epoch_after_ext;
  ASSERT_EQ(sm->postEvent("ev.self_ext"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(mission_enter, 1);
  EXPECT_EQ(mission_exit, 0);
  EXPECT_EQ(p2_enter, 3);
  EXPECT_EQ(p2_exit, 2);
  EXPECT_GT(p2_epoch_after_ext, epoch_before_self);
}

// 验证有界队列、PendingPreempt、Critical 急停挤占与 switchTaskAsync 协同（用例 E2E-T3-03）
TEST(Tier3_CorePairwise, E2E_T3_03_QueuePreemptCriticalOverride) {
  // 容量为 3 的有界队列选项
  StateMachineOptions opts;
  opts.max_event_queue_size = 3;

  // 永不主动结束清理的导航状态
  std::shared_ptr<AsyncPreemptTestState> nav_state =
      std::make_shared<AsyncPreemptTestState>("nav", 99, false, true);

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder.addState(nav_state)
      .addLambdaState("docking", [](LambdaState&) {})
      .addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("estop",
                      [](LambdaState& s) { s.preemptable(false); })
      .setInitialState("nav")
      .addGlobalTransition("ev.estop", "estop")
      .addTransition(TransitionRule("estop", "ev.n1", "", TransitionKind::Internal))
      .addTransition(TransitionRule("estop", "ev.n2", "", TransitionKind::Internal));

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 第 1 步：触发异步抢占微阶段
  std::future<ErrorCode> f1 = sm->switchTaskAsync("docking", PreemptPolicy::Graceful);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_TRUE(sm->isPreempting());
  EXPECT_EQ(f1.wait_for(std::chrono::milliseconds(0)),
            std::future_status::timeout);

  // 第 2 步：在 PendingPreempt 期间填满 3 个队列槽位
  EXPECT_EQ(sm->postEvent("ev.n1", EventPriority::Low), ErrorCode::Ok);
  EXPECT_EQ(sm->postEvent("ev.n2", EventPriority::Normal), ErrorCode::Ok);
  std::future<ErrorCode> f2 = sm->switchTaskAsync("idle", PreemptPolicy::Graceful);

  // 第 3 步：普通事件触发队列满错误
  EXPECT_EQ(sm->postEvent("ev.overflow", EventPriority::Normal),
            ErrorCode::QueueFull);

  // 第 4 步：Critical 急停挤占低优先级槽位并立即覆盖 PendingPreempt
  EXPECT_EQ(sm->postEvent("ev.estop", EventPriority::Critical), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_FALSE(sm->isPreempting());
  EXPECT_EQ(sm->currentLeafState(), "estop");
  EXPECT_NE(f1.get(), ErrorCode::Ok);

  // 后续 f2 因 estop 不可抢占而被干净拒绝
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(f2.get(), ErrorCode::PreemptRejected);
  EXPECT_EQ(sm->currentLeafState(), "estop");
}

// 验证 CancelToken::onCancel 与 PendingPreempt 超时兜底协同（用例 E2E-T3-04）
TEST(Tier3_CorePairwise, E2E_T3_04_CancelCallbackAndPreemptTimeout) {
  // 模拟时钟实例
  std::shared_ptr<MockClock> clock = std::make_shared<MockClock>();
  // 观测器实例
  std::shared_ptr<RecordingObserver> obs =
      std::make_shared<RecordingObserver>();

  // 始终无法清理完成的测试状态
  std::shared_ptr<AsyncPreemptTestState> hang_state =
      std::make_shared<AsyncPreemptTestState>("cleanup_hang", 99999, false, true);
  // 200ms 抢占超时配置
  StateConfig hang_cfg;
  hang_cfg.preempt_timeout = std::chrono::milliseconds(200);

  // 状态机配置选项
  StateMachineOptions opts;
  opts.clock = clock;

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder.addState(hang_state, builtin::kRootStateId, hang_cfg)
      .addLambdaState("recovered", [](LambdaState&) {})
      .setInitialState("cleanup_hang")
      .addObserver(obs);

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 发起异步切换
  std::future<ErrorCode> fut =
      sm->switchTaskAsync("recovered", PreemptPolicy::Graceful);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(hang_state->cancel_cb_count.load(), 1);
  EXPECT_TRUE(sm->isPreempting());
  EXPECT_EQ(obs->preempts.size(), 1u);

  clock->advance(std::chrono::milliseconds(100));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_TRUE(sm->isPreempting());
  EXPECT_EQ(fut.wait_for(std::chrono::milliseconds(0)),
            std::future_status::timeout);

  clock->advance(std::chrono::milliseconds(110));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_FALSE(sm->isPreempting());
  EXPECT_EQ(sm->currentLeafState(), "recovered");
  EXPECT_EQ(fut.get(), ErrorCode::Ok);
  EXPECT_GE(obs->timeouts.size(), 1u);
}

// 验证 MockClock + StateConfig::timeout + kEventStateTimeout 冒泡协同（用例 E2E-T3-05）
TEST(Tier3_CorePairwise, E2E_T3_05_MockClockTimeoutAndHsmBubbling) {
  // 模拟时钟实例
  std::shared_ptr<MockClock> clock = std::make_shared<MockClock>();
  // 观测器实例
  std::shared_ptr<RecordingObserver> obs =
      std::make_shared<RecordingObserver>();
  // 在 t=300ms 时观测到的驻留时长
  Duration seen_dwell = Duration::zero();

  // 子状态 500ms 超时配置
  StateConfig step_cfg;
  step_cfg.timeout = std::chrono::milliseconds(500);

  // 状态机配置选项
  StateMachineOptions opts;
  opts.clock = clock;

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder.addCompositeState("work", "work/step1")
      .addLambdaState(
          "work/step1",
          [&seen_dwell](LambdaState& s) {
            s.onUpdate([&seen_dwell](StateContext& ctx, Duration) {
              seen_dwell = ctx.timeInState();
              return UpdateResult::Running;
            });
          },
          "work", step_cfg)
      .addLambdaState("timeout_handler", [](LambdaState&) {})
      .setInitialState("work")
      .onTimeout("work", "timeout_handler")
      .addObserver(obs);

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  clock->advance(std::chrono::milliseconds(300));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "work/step1");
  EXPECT_EQ(seen_dwell, std::chrono::milliseconds(300));

  clock->advance(std::chrono::milliseconds(220));
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "timeout_handler");
  ASSERT_EQ(obs->timeouts.size(), 1u);
  EXPECT_EQ(obs->timeouts[0], "work/step1");
}

// 验证拦截器链短路、多优先级守卫回落与观测器审计协同（用例 E2E-T3-07）
TEST(Tier3_CorePairwise, E2E_T3_07_InterceptorChainGuardFallthroughObserver) {
  // 观测器实例
  std::shared_ptr<RecordingObserver> obs =
      std::make_shared<RecordingObserver>();

  // 第一个安全联锁拦截器
  std::shared_ptr<ConfigurableInterceptor> icp1 =
      std::make_shared<ConfigurableInterceptor>(
          [](const TransitionRule&, const StateContext& ctx, const Event&) {
            if (!ctx.blackboard().getOr<bool>("interlock_ok", false)) {
              return InterceptDecision(false, "interlock_open");
            }
            return InterceptDecision(true);
          });

  // 第二个审计拦截器
  std::shared_ptr<ConfigurableInterceptor> icp2 =
      std::make_shared<ConfigurableInterceptor>(
          [](const TransitionRule&, const StateContext&, const Event&) {
            return InterceptDecision(true);
          });

  // 状态机构建器实例
  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("active", [](LambdaState&) {})
      .setInitialState("idle")
      .addTransition(TransitionRule(
          "idle", "ev.go", "active", TransitionKind::External,
          [](const StateContext&, const Event&) { return false; }, nullptr, 10))
      .addTransition(TransitionRule(
          "idle", "ev.go", "active", TransitionKind::External,
          [](const StateContext&, const Event&) { return true; }, nullptr, 5))
      .addObserver(obs)
      .addInterceptor(icp1)
      .addInterceptor(icp2);

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 第 1 步：联锁未打开时被 icp1 拦截，icp2 不应被调用
  ASSERT_EQ(sm->postEvent("ev.go"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "idle");
  EXPECT_EQ(icp1->call_count.load(), 1);
  EXPECT_EQ(icp2->call_count.load(), 0);
  ASSERT_EQ(obs->rejected.size(), 1u);
  EXPECT_EQ(obs->rejected[0].reason, "interlock_open");

  // 第 2 步：打开联锁后两个拦截器依次放行
  sm->blackboard()->set<bool>("interlock_ok", true);
  ASSERT_EQ(sm->postEvent("ev.go"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "active");
  EXPECT_EQ(icp1->call_count.load(), 2);
  EXPECT_EQ(icp2->call_count.load(), 1);
  ASSERT_EQ(obs->transitions.size(), 1u);
  EXPECT_TRUE(obs->transitions[0].accepted);
}

// 验证 TaskRegistry + IConfigLoader + 黑板初始化参数 + 图导出器协同（用例 E2E-T3-08）
TEST(Tier3_CorePairwise, E2E_T3_08_RegistryConfigLoaderAndExporters) {
  // 任务注册表实例
  TaskRegistry registry;
  registry.registerStateType<ParamTaskState>("param_leaf");

  // 写入临时配置文件
  const std::string cfg_path = ::testing::TempDir() + "easy_sm_e2e_t3_08.conf";
  {
    // 写入配置失败时直接报告文件路径
    std::ofstream ofs(cfg_path.c_str());
    ASSERT_TRUE(ofs) << cfg_path;
    ofs << "state idle param_leaf root 0.0\n"
        << "composite ops ops/scan Shallow root\n"
        << "state ops/scan param_leaf ops 1.5\n"
        << "initial idle\n"
        << "transition idle ev.begin ops\n";
  }

  // 加载配置到构建器
  SimpleTextConfigLoader loader;
  StateMachineBuilder builder;
  ASSERT_EQ(loader.loadInto(cfg_path, registry, builder), ErrorCode::Ok);
  std::remove(cfg_path.c_str());

  // 校验错误描述
  std::string err;
  ASSERT_EQ(builder.validate(&err), ErrorCode::Ok);
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 导出的 Mermaid 文本与 DOT 文本
  const std::string mermaid_idle = sm->exportGraph(MermaidExporter());
  const std::string dot_idle = sm->exportGraph(DotExporter());
  EXPECT_NE(mermaid_idle.find("stateDiagram-v2"), std::string::npos);
  EXPECT_NE(mermaid_idle.find("[H]"), std::string::npos);
  EXPECT_NE(dot_idle.find("digraph"), std::string::npos);

  ASSERT_EQ(sm->postEvent("ev.begin"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "ops/scan");
  EXPECT_DOUBLE_EQ(sm->blackboard()->get<double>("ops/scan.target_speed"), 1.5);

  const std::string mermaid_scan = sm->exportGraph(MermaidExporter());
  const std::string dot_scan = sm->exportGraph(DotExporter());
  EXPECT_NE(mermaid_scan.find("ops/scan"), std::string::npos);
  EXPECT_NE(dot_scan.find("ops/scan"), std::string::npos);
}

// 验证纯事件驱动 WakeupCallback + processEvents + 重入观测器无死锁（用例 E2E-T3-09）
TEST(Tier3_CorePairwise, E2E_T3_09_WakeupProcessEventsReentrantObserver) {
  // 唤醒条件变量与互斥锁
  std::mutex wake_mtx;
  std::condition_variable wake_cv;
  std::atomic<bool> woken{false};
  std::atomic<bool> stop_worker{false};

  // 状态机配置选项
  StateMachineOptions opts;
  opts.wakeup_callback = [&]() {
    {
      std::lock_guard<std::mutex> lock(wake_mtx);
      woken.store(true);
    }
    wake_cv.notify_one();
  };

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("step1", [](LambdaState&) {})
      .addLambdaState("step2", [](LambdaState&) {})
      .setInitialState("idle")
      .addTransition("idle", "ev.to_step1", "step1")
      .addTransition("step1", "ev.to_step2", "step2");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);

  // 定义在进入 step1 时重入查询状态机并投递事件的观测器
  class ReentrantObserver : public IStateMachineObserver {
   public:
    // 构造函数传入状态机指针与到达 step2 的条件变量通知
    ReentrantObserver(StateMachine* machine,
                      std::atomic<bool>& reached,
                      std::mutex& mtx,
                      std::condition_variable& cv)
        : sm_(machine), reached_(reached), mtx_(mtx), cv_(cv) {}

    // 进入状态回调内并发安全地查询状态机属性并重入投递事件
    void onStateEnter(const StateId& id, TimePoint) override {
      if (id == "step1") {
        (void)sm_->activeStatePath();
        (void)sm_->availableEvents();
        (void)sm_->exportGraph(MermaidExporter());
        EXPECT_EQ(sm_->postEvent("ev.to_step2"), ErrorCode::Ok);
      } else if (id == "step2") {
        {
          std::lock_guard<std::mutex> lock(mtx_);
          reached_.store(true);
        }
        cv_.notify_all();
      }
    }

   private:
    // 状态机裸指针
    StateMachine* sm_;
    // 到达 step2 标志引用
    std::atomic<bool>& reached_;
    // 同步互斥锁引用
    std::mutex& mtx_;
    // 同步条件变量引用
    std::condition_variable& cv_;
  };

  // 到达 step2 同步状态
  std::atomic<bool> reached_step2{false};
  std::mutex done_mtx;
  std::condition_variable done_cv;
  sm->addObserver(std::make_shared<ReentrantObserver>(sm.get(), reached_step2,
                                                      done_mtx, done_cv));

  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 启动后台纯事件处理线程
  std::thread worker([&]() {
    while (!stop_worker.load()) {
      std::unique_lock<std::mutex> lock(wake_mtx);
      wake_cv.wait_for(lock, std::chrono::milliseconds(50),
                       [&]() { return woken.load() || stop_worker.load(); });
      woken.store(false);
      lock.unlock();
      (void)sm->processEvents(64);
    }
  });

  ASSERT_EQ(sm->postEvent("ev.to_step1"), ErrorCode::Ok);
  {
    std::unique_lock<std::mutex> lock(done_mtx);
    EXPECT_TRUE(done_cv.wait_for(lock, std::chrono::seconds(2),
                                 [&]() { return reached_step2.load(); }));
  }

  stop_worker.store(true);
  wake_cv.notify_all();
  worker.join();
  EXPECT_EQ(sm->currentLeafState(), "step2");
}

// 验证自定义序列化器与子作用域摘要在纯 C++14 消费者下的协同（用例 E2E-T3-10）
TEST(Tier3_CorePairwise, E2E_T3_10_CustomSerializerAndScopedDump) {
  Blackboard::registerSerializer<PairwiseWaypoint2D>(
      [](const PairwiseWaypoint2D& wp) {
        return "(" + std::to_string(static_cast<int>(wp.x)) + "," +
               std::to_string(static_cast<int>(wp.y)) + ")";
      });

  // 根黑板实例
  std::shared_ptr<Blackboard> root_bb = Blackboard::createRoot();
  root_bb->set<PairwiseWaypoint2D>("home_wp", PairwiseWaypoint2D{1.5, -2.0});

  // 局部与全局摘要快照映射
  std::unordered_map<std::string, std::string> full_summary;
  std::unordered_map<std::string, std::string> local_summary;

  // 状态机配置选项
  StateMachineOptions opts;
  opts.blackboard = root_bb;

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder
      .addLambdaState("S",
                      [&](LambdaState& s) {
                        s.onEnter([&](StateContext& ctx) {
                          ctx.localBlackboard().set<int>("local_step", 7);
                          full_summary = ctx.localBlackboard().dumpSummary(true);
                          local_summary = ctx.localBlackboard().dumpSummary(false);
                        });
                      })
      .setInitialState("S");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  ASSERT_EQ(full_summary.count("home_wp"), 1u);
  ASSERT_EQ(full_summary.count("local_step"), 1u);
  EXPECT_EQ(full_summary.at("home_wp"), "(1,-2)");
  EXPECT_EQ(full_summary.at("local_step"), "7");
  EXPECT_EQ(local_summary.count("home_wp"), 0u);
  ASSERT_EQ(local_summary.count("local_step"), 1u);
}

}  // 结束匿名命名空间
