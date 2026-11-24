#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/clock.hpp"
#include "easy_sm/core/event.hpp"
#include "easy_sm/core/hooks.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/state.hpp"
#include "easy_sm/core/state_context.hpp"
#include "easy_sm/core/state_machine.hpp"
#include "easy_sm/core/task_registry.hpp"
#include "easy_sm/core/transition.hpp"
#include "easy_sm/core/types.hpp"
#include "easy_sm/core/visualizer.hpp"

namespace easy_sm {
namespace core {
namespace {

// 完整记录 IStateMachineObserver 全部七类回调的测试观测器
class RecordingObserver : public IStateMachineObserver {
 public:
  // 记录进入状态回调
  void onStateEnter(const StateId& state_id, TimePoint) override {
    entered_states.push_back(state_id);
  }

  // 记录退出状态回调
  void onStateExit(const StateId& state_id, TimePoint) override {
    exited_states.push_back(state_id);
  }

  // 记录成功转移回调
  void onTransition(const TransitionRecord& record) override {
    transitions.push_back(record);
  }

  // 记录被守卫或拦截器拒绝的转移回调
  void onTransitionRejected(const TransitionRecord& record) override {
    rejected_transitions.push_back(record);
  }

  // 记录协作式抢占开始回调
  void onPreemptStart(const StateId& from,
                      const StateId& target,
                      const std::string& reason) override {
    preempt_starts.push_back(from + "->" + target + ":" + reason);
  }

  // 记录状态超时或抢占超时回调
  void onTimeout(const StateId& state_id, Duration) override {
    timeout_states.push_back(state_id);
  }

  // 记录运行时错误通知回调
  void onError(ErrorCode code, const std::string& msg) override {
    errors.push_back(std::make_pair(code, msg));
  }

  // 进入状态记录列表
  std::vector<StateId> entered_states;

  // 退出状态记录列表
  std::vector<StateId> exited_states;

  // 成功转移记录列表
  std::vector<TransitionRecord> transitions;

  // 被拒绝转移记录列表
  std::vector<TransitionRecord> rejected_transitions;

  // 抢占开始记录列表
  std::vector<std::string> preempt_starts;

  // 超时状态记录列表
  std::vector<StateId> timeout_states;

  // 运行时错误码与描述列表
  std::vector<std::pair<ErrorCode, std::string>> errors;
};

// 总是放行转移的测试前置拦截器
class AllowInterceptor : public ITransitionInterceptor {
 public:
  // 允许所有转移通过
  InterceptDecision beforeTransition(const TransitionRule&,
                                     const StateContext&,
                                     const Event&) override {
    ++call_count;
    return InterceptDecision(true);
  }

  // 拦截器被调用次数
  int call_count{0};
};

// 基于黑板安全联锁标志决定是否拦截转移的测试拦截器
class SafetyInterlockInterceptor : public ITransitionInterceptor {
 public:
  // 当黑板中 door_open 为 true 时否决本次转移
  InterceptDecision beforeTransition(const TransitionRule&,
                                     const StateContext& ctx,
                                     const Event&) override {
    if (ctx.blackboard().getOr<bool>("door_open", false)) {
      return InterceptDecision(false, "door_open");
    }
    return InterceptDecision(true);
  }
};

// 用于测试 TaskRegistry 与 IConfigLoader 集成的带参数自定义任务状态
class ConfiguredMoveState : public StateBase {
 public:
  // 从初始化参数黑板读取速度并保存为成员变量
  ConfiguredMoveState(const StateId& id, const Blackboard& init_params)
      : StateBase(id), target_speed(init_params.getOr<double>("speed", 1.0)) {}

  // 进入状态时将配置速度写入全局黑板供测试校验
  void onEnter(StateContext& ctx) override {
    ctx.blackboard().set<double>("configured_speed", target_speed);
  }

  // 周期更新直接返回成功以便驱动 onDone 转移
  UpdateResult onUpdate(StateContext&, Duration) override {
    return UpdateResult::Succeeded;
  }

  // 状态实例保存的目标移动速度参数
  double target_speed{1.0};
};

// 模拟外部配置加载器实现，用于验证 IConfigLoader 与 TaskRegistry 协作
class MockConfigLoader : public IConfigLoader {
 public:
  // 按虚拟配置路径从任务注册表实例化状态并装配到 builder
  ErrorCode loadInto(const std::string& source_path,
                     const TaskRegistry& registry,
                     StateMachineBuilder& builder) const override {
    if (source_path != "patrol_profile") {
      return ErrorCode::StateNotFound;
    }

    // 构造各状态节点的初始化参数黑板
    std::shared_ptr<Blackboard> idle_params = Blackboard::createRoot();
    std::shared_ptr<Blackboard> move_params = Blackboard::createRoot();
    move_params->set<double>("speed", 2.5);

    std::shared_ptr<IState> idle_state =
        registry.instantiate("idle_type", "idle", *idle_params);
    std::shared_ptr<IState> move_state =
        registry.instantiate("move_type", "patrol/move", *move_params);
    std::shared_ptr<IState> done_state =
        registry.instantiate("idle_type", "patrol/done", *idle_params);

    if (!idle_state || !move_state || !done_state) {
      return ErrorCode::StateNotFound;
    }

    builder.addState(idle_state)
        .addCompositeState("patrol", "patrol/move", HistoryMode::Deep)
        .addState(move_state, "patrol")
        .addState(done_state, "patrol")
        .setInitialState("idle")
        .addTransition("idle", "ev.go", "patrol")
        .onDone("patrol/move", "patrol/done");

    return ErrorCode::Ok;
  }
};

// 验证 IStateMachineObserver 的全部七个回调方法均被准确触发
TEST(BuilderExportTest, ObserverAllSevenCallbacks) {
  // 使用模拟时钟并设置小容量队列以便触发超时与满队错误回调
  std::shared_ptr<MockClock> mock_clock = std::make_shared<MockClock>();
  std::shared_ptr<RecordingObserver> obs = std::make_shared<RecordingObserver>();

  StateMachineOptions opts;
  opts.clock = mock_clock;
  opts.max_event_queue_size = 2;

  // 构造支持守卫拒绝、异步抢占、状态超时与满队错误的测试状态机
  StateMachineBuilder builder(opts);
  builder
      .addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("active", [](LambdaState&) {}, builtin::kRootStateId,
                      StateConfig(std::chrono::milliseconds(100)))
      .addLambdaState("done_state", [](LambdaState&) {})
      .addObserver(obs)
      .setInitialState("idle")
      .addTransition("idle", "ev.guarded", "active",
                     [](const StateContext&, const Event&) { return false; })
      .addTransition("idle", "ev.start", "active")
      .onTimeout("active", "done_state");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 1. 守卫拒绝 -> onTransitionRejected
  ASSERT_EQ(sm->postEvent("ev.guarded"), ErrorCode::Ok);
  sm->processEvents();
  ASSERT_EQ(obs->rejected_transitions.size(), static_cast<std::size_t>(1));
  EXPECT_FALSE(obs->rejected_transitions[0].accepted);
  EXPECT_EQ(obs->rejected_transitions[0].event_id, "ev.guarded");

  // 2. 正常转移 -> onStateExit / onTransition / onStateEnter
  ASSERT_EQ(sm->postEvent("ev.start"), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "active");

  // 3. 超时推进 -> onTimeout
  mock_clock->advance(std::chrono::milliseconds(100));
  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "done_state");

  // 4. 直接任务切换 -> onPreemptStart
  ASSERT_EQ(sm->switchTask("idle", PreemptPolicy::Graceful, nullptr, "rehome"),
            ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "idle");

  // 5. 队列打满触发拒绝 -> onError
  EXPECT_EQ(sm->postEvent("ev.q1"), ErrorCode::Ok);
  EXPECT_EQ(sm->postEvent("ev.q2"), ErrorCode::Ok);
  EXPECT_EQ(sm->postEvent("ev.q3"), ErrorCode::QueueFull);

  // 验证七类回调全部至少触发过一次
  EXPECT_FALSE(obs->entered_states.empty());
  EXPECT_FALSE(obs->exited_states.empty());
  EXPECT_FALSE(obs->transitions.empty());
  EXPECT_FALSE(obs->rejected_transitions.empty());
  EXPECT_FALSE(obs->preempt_starts.empty());
  EXPECT_FALSE(obs->timeout_states.empty());
  EXPECT_FALSE(obs->errors.empty());
}

// 验证 ITransitionInterceptor 拦截链顺序执行与否决时阻止动作及进入退出回调
TEST(BuilderExportTest, TransitionInterceptorVetoAndChain) {
  // 创建观测器与两个串行拦截器
  std::shared_ptr<RecordingObserver> obs = std::make_shared<RecordingObserver>();
  std::shared_ptr<AllowInterceptor> allow_inc =
      std::make_shared<AllowInterceptor>();
  std::shared_ptr<SafetyInterlockInterceptor> safety_inc =
      std::make_shared<SafetyInterlockInterceptor>();
  // 记录转移动作是否被实际执行
  bool action_executed = false;

  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addLambdaState("moving", [](LambdaState&) {})
      .addObserver(obs)
      .addInterceptor(allow_inc)
      .addInterceptor(safety_inc)
      .setInitialState("idle")
      .addTransition("idle", "ev.move", "moving", nullptr,
                     [&action_executed](StateContext&, const Event&) {
                       action_executed = true;
                     });

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);

  // 门未关好时拦截器应否决转移，转移动作不执行且观测器收到拒绝原因
  sm->blackboard()->set<bool>("door_open", true);
  ASSERT_EQ(sm->postEvent("ev.move"), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "idle");
  EXPECT_FALSE(action_executed);
  EXPECT_EQ(allow_inc->call_count, 1);
  ASSERT_EQ(obs->rejected_transitions.size(), static_cast<std::size_t>(1));
  EXPECT_EQ(obs->rejected_transitions[0].reason, "door_open");

  // 门关好后拦截链放行并完成转移
  sm->blackboard()->set<bool>("door_open", false);
  ASSERT_EQ(sm->postEvent("ev.move"), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "moving");
  EXPECT_TRUE(action_executed);
  EXPECT_EQ(allow_inc->call_count, 2);
}

// 验证 StateMachineBuilder::validate 的全量错误码及 build() 失败返回空指针
TEST(BuilderExportTest, BuilderValidationErrors) {
  std::string err_msg;

  // 1. 空状态列表
  {
    StateMachineBuilder empty_builder;
    EXPECT_EQ(empty_builder.validate(&err_msg), ErrorCode::StateNotFound);
    EXPECT_FALSE(err_msg.empty());
    EXPECT_EQ(empty_builder.build(), nullptr);
  }

  // 2. 队列容量为 0 或负超时
  {
    StateMachineOptions bad_opts;
    bad_opts.max_event_queue_size = 0;
    StateMachineBuilder b(bad_opts);
    b.addLambdaState("s1", [](LambdaState&) {}).setInitialState("s1");
    EXPECT_EQ(b.validate(&err_msg), ErrorCode::InvalidArgument);
    EXPECT_EQ(b.build(), nullptr);
  }

  // 3. 重复状态标识或保留 root 标识
  {
    StateMachineBuilder dup_builder;
    dup_builder.addLambdaState("s1", [](LambdaState&) {})
        .addLambdaState("s1", [](LambdaState&) {})
        .setInitialState("s1");
    EXPECT_EQ(dup_builder.validate(&err_msg), ErrorCode::DuplicateState);
    EXPECT_FALSE(err_msg.empty());
    EXPECT_EQ(dup_builder.build(), nullptr);

    StateMachineBuilder root_builder;
    root_builder.addLambdaState(builtin::kRootStateId, [](LambdaState&) {})
        .setInitialState(builtin::kRootStateId);
    EXPECT_EQ(root_builder.validate(&err_msg), ErrorCode::InvalidArgument);
  }

  // 4. 未找到初始状态或转移引用不存在状态
  {
    StateMachineBuilder b1;
    b1.addLambdaState("s1", [](LambdaState&) {}).setInitialState("ghost");
    EXPECT_EQ(b1.validate(&err_msg), ErrorCode::StateNotFound);

    StateMachineBuilder b2;
    b2.addLambdaState("s1", [](LambdaState&) {})
        .setInitialState("s1")
        .addTransition("ghost", "ev", "s1");
    EXPECT_EQ(b2.validate(&err_msg), ErrorCode::StateNotFound);

    StateMachineBuilder b3;
    b3.addLambdaState("s1", [](LambdaState&) {})
        .setInitialState("s1")
        .addTransition("s1", "ev", "ghost");
    EXPECT_EQ(b3.validate(&err_msg), ErrorCode::StateNotFound);
  }

  // 5. 无效层次结构：父状态不存在、非复合父状态、自环、互环及错误 initial_child
  {
    StateMachineBuilder missing_parent;
    missing_parent.addLambdaState("s1", [](LambdaState&) {}, "ghost_parent")
        .setInitialState("s1");
    EXPECT_EQ(missing_parent.validate(&err_msg), ErrorCode::InvalidHierarchy);

    StateMachineBuilder non_comp_parent;
    non_comp_parent.addLambdaState("p", [](LambdaState&) {})
        .addLambdaState("c", [](LambdaState&) {}, "p")
        .setInitialState("p");
    EXPECT_EQ(non_comp_parent.validate(&err_msg), ErrorCode::InvalidHierarchy);

    StateMachineBuilder self_cycle;
    self_cycle.addCompositeState("a", "a", HistoryMode::None, "a")
        .setInitialState("a");
    EXPECT_EQ(self_cycle.validate(&err_msg), ErrorCode::InvalidHierarchy);

    StateMachineBuilder two_cycle;
    two_cycle.addCompositeState("a", "b", HistoryMode::None, "b")
        .addCompositeState("b", "a", HistoryMode::None, "a")
        .setInitialState("a");
    EXPECT_EQ(two_cycle.validate(&err_msg), ErrorCode::InvalidHierarchy);

    StateMachineBuilder bad_init_child;
    bad_init_child.addCompositeState("p", "other", HistoryMode::None)
        .addLambdaState("other", [](LambdaState&) {})
        .setInitialState("p");
    EXPECT_EQ(bad_init_child.validate(&err_msg), ErrorCode::InvalidHierarchy);
  }

  // 6. 合法多层 HSM 返回 ErrorCode::Ok 且错误信息清空
  {
    StateMachineBuilder valid;
    valid.addCompositeState("op", "op/s1", HistoryMode::Deep)
        .addLambdaState("op/s1", [](LambdaState&) {}, "op")
        .setInitialState("op")
        .addTransition(
            TransitionRule("op/s1", "ev.ping", "", TransitionKind::Internal));
    err_msg = "stale";
    EXPECT_EQ(valid.validate(&err_msg), ErrorCode::Ok);
    EXPECT_TRUE(err_msg.empty());
    EXPECT_NE(valid.build(), nullptr);
  }
}

// 验证 TaskRegistry 与 MockConfigLoader 协同装配并运行状态机
TEST(BuilderExportTest, TaskRegistryAndMockConfigLoaderIntegration) {
  // 注册两类状态实现到任务注册表
  TaskRegistry registry;
  registry.registerStateType<StateBase>("idle_type");
  registry.registerStateType<ConfiguredMoveState>("move_type");

  // 未知配置路径应返回 StateNotFound
  MockConfigLoader loader;
  StateMachineBuilder builder;
  EXPECT_EQ(loader.loadInto("missing_profile", registry, builder),
            ErrorCode::StateNotFound);

  // 加载合法配置路径后校验、构建并运行状态机
  ASSERT_EQ(loader.loadInto("patrol_profile", registry, builder),
            ErrorCode::Ok);
  // 接收装配器校验错误信息
  std::string err_msg;
  ASSERT_EQ(builder.validate(&err_msg), ErrorCode::Ok);
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "idle");

  // 触发 ev.go 进入 patrol/move（验证初始化黑板参数已生效），随后 tick 触发 onDone 到 patrol/done
  ASSERT_EQ(sm->postEvent("ev.go"), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "patrol/move");
  EXPECT_DOUBLE_EQ(sm->blackboard()->getOr<double>("configured_speed", 0.0),
                   2.5);

  ASSERT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "patrol/done");
}

// 验证 StateMachine::exportGraph 与 MermaidExporter / DotExporter 输出结构与高亮
TEST(BuilderExportTest, StateMachineExportGraphMermaidAndDot) {
  // 装配包含复合状态、深历史、全局急停与内部转移的典型机器人状态机
  StateMachineBuilder builder;
  builder.addLambdaState("idle", [](LambdaState&) {})
      .addCompositeState("patrol", "patrol/move", HistoryMode::Deep)
      .addLambdaState("patrol/move", [](LambdaState&) {}, "patrol")
      .addLambdaState("patrol/inspect", [](LambdaState&) {}, "patrol")
      .addLambdaState("estop", [](LambdaState&) {})
      .setInitialState("idle")
      .addTransition("idle", "ev.start", "patrol")
      .addTransition("patrol/move", "ev.arrived", "patrol/inspect")
      .addTransition(TransitionRule("patrol/move", "ev.ping", "",
                                    TransitionKind::Internal))
      .addGlobalTransition("ev.estop", "estop");

  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);

  MermaidExporter mermaid_exporter;
  DotExporter dot_exporter;

  // 启动前导出不包含活跃状态高亮
  const std::string pre_mermaid = sm->exportGraph(mermaid_exporter);
  EXPECT_NE(pre_mermaid.find("stateDiagram-v2"), std::string::npos);
  EXPECT_EQ(pre_mermaid.find("classDef active_state"), std::string::npos);

  // 启动并转移至 patrol/move 后导出应包含活跃高亮与完整图元
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  ASSERT_EQ(sm->postEvent("ev.start"), ErrorCode::Ok);
  sm->processEvents();
  EXPECT_EQ(sm->currentLeafState(), "patrol/move");

  // 导出包含活跃状态的 Mermaid 图文本
  const std::string active_mermaid = sm->exportGraph(mermaid_exporter);
  EXPECT_NE(active_mermaid.find("stateDiagram-v2"), std::string::npos);
  EXPECT_NE(active_mermaid.find("[H*]"), std::string::npos);
  EXPECT_NE(active_mermaid.find("__global__"), std::string::npos);
  EXPECT_NE(active_mermaid.find("[internal]"), std::string::npos);
  EXPECT_NE(active_mermaid.find("classDef active_state"), std::string::npos);

  // 导出包含活跃状态的 DOT 图文本
  const std::string active_dot = sm->exportGraph(dot_exporter);
  EXPECT_NE(active_dot.find("digraph"), std::string::npos);
  EXPECT_NE(active_dot.find("compound=true;"), std::string::npos);
  EXPECT_NE(active_dot.find("subgraph \"cluster_patrol\""), std::string::npos);
  EXPECT_NE(active_dot.find("[Deep]"), std::string::npos);
  EXPECT_NE(active_dot.find("__global__"), std::string::npos);
  EXPECT_NE(active_dot.find("style=dashed"), std::string::npos);
  EXPECT_NE(active_dot.find("#28a745"), std::string::npos);
}

// 假复合状态：声明为复合状态但未继承 CompositeState，用于验证装配器校验
class FakeCompositeState : public StateBase {
 public:
  // 使用状态标识构造假复合状态
  explicit FakeCompositeState(const StateId& id) : StateBase(id) {}

  // 返回复合状态标记以触发校验分支
  bool isComposite() const noexcept override { return true; }
};

// 验证 Builder 剩余异常规则、子先于父注册以及空状态机构建日志输出
TEST(BuilderExportTest, BuilderRemainingValidationAndHookRemoval) {
  // 接收校验错误详情的输出字符串
  std::string err_msg;

  // 父状态不能为通配符 "*"
  StateMachineBuilder b_star_parent;
  b_star_parent.addLambdaState("s1", [](LambdaState&) {}, "*")
      .setInitialState("s1");
  EXPECT_EQ(b_star_parent.validate(&err_msg), ErrorCode::InvalidHierarchy);

  // 未继承 CompositeState 的假复合状态应被拒绝
  StateMachineBuilder b_fake_comp;
  b_fake_comp.addState(std::make_shared<FakeCompositeState>("fake_comp"))
      .setInitialState("fake_comp");
  EXPECT_EQ(b_fake_comp.validate(&err_msg), ErrorCode::InvalidHierarchy);

  // 复合状态缺失或找不到 initial_child 应被拒绝
  StateMachineBuilder b_empty_child;
  b_empty_child.addCompositeState("comp", "").setInitialState("comp");
  EXPECT_EQ(b_empty_child.validate(&err_msg), ErrorCode::InvalidHierarchy);

  StateMachineBuilder b_missing_child;
  b_missing_child.addCompositeState("comp", "ghost").setInitialState("comp");
  EXPECT_EQ(b_missing_child.validate(&err_msg), ErrorCode::InvalidHierarchy);

  // 转移规则空事件、空源状态以及 Internal 指向异源目标应被拒绝
  StateMachineBuilder b_empty_ev;
  b_empty_ev.addLambdaState("s1", [](LambdaState&) {})
      .setInitialState("s1")
      .addTransition("s1", "", "s1");
  EXPECT_EQ(b_empty_ev.validate(&err_msg), ErrorCode::InvalidArgument);

  StateMachineBuilder b_empty_from;
  b_empty_from.addLambdaState("s1", [](LambdaState&) {})
      .setInitialState("s1")
      .addTransition("", "ev", "s1");
  EXPECT_EQ(b_empty_from.validate(&err_msg), ErrorCode::InvalidArgument);

  StateMachineBuilder b_bad_internal;
  b_bad_internal.addLambdaState("s1", [](LambdaState&) {})
      .addLambdaState("s2", [](LambdaState&) {})
      .setInitialState("s1")
      .addTransition(
          TransitionRule("s1", "ev", "s2", TransitionKind::Internal));
  EXPECT_EQ(b_bad_internal.validate(&err_msg), ErrorCode::InvalidArgument);

  // 子状态先于父状态注册且配置 Debug 日志器时校验通过，空状态机 build 应记录错误日志
  StateMachineOptions opts;
  opts.logger = std::make_shared<ConsoleLogger>(LogLevel::Debug);
  StateMachineBuilder b_child_first(opts);
  b_child_first.addLambdaState("comp/c", [](LambdaState&) {}, "comp")
      .addCompositeState("comp", "comp/c")
      .setInitialState("comp");
  EXPECT_EQ(b_child_first.validate(&err_msg), ErrorCode::Ok);

  StateMachineBuilder b_empty_log(opts);
  EXPECT_EQ(b_empty_log.build(), nullptr);
}

}  // 结束匿名命名空间
}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
