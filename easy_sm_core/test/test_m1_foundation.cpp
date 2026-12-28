#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/cancel_token.hpp"
#include "easy_sm/core/clock.hpp"
#include "easy_sm/core/event.hpp"
#include "easy_sm/core/hooks.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/logger.hpp"
#include "easy_sm/core/state.hpp"
#include "easy_sm/core/state_context.hpp"
#include "easy_sm/core/task_registry.hpp"
#include "easy_sm/core/transition.hpp"
#include "easy_sm/core/types.hpp"
#include "easy_sm/core/visualizer.hpp"

namespace easy_sm {
namespace core {
namespace {

// 用于测试黑板自定义序列化器的位姿结构体
struct TestPose {
  // 横坐标数值
  double x{0.0};

  // 纵坐标数值
  double y{0.0};
};

// 用于测试黑板默认兜底字符串化器的未注册结构体
struct UnregisteredTag {
  // 标签编码
  int code{0};
};

// 用于测试 StateContext 事件投递解耦的模拟接收端
class MockStateContextSink : public IStateContextSink {
 public:
  // 记录普通投递的事件并返回预设结果
  ErrorCode postEvent(const Event& event) override {
    posted_events.push_back(event);
    return ErrorCode::Ok;
  }

  // 仅当世代号与期望值一致时记录事件
  bool postEventIfCurrent(ExecutionEpoch epoch, const Event& event) override {
    if (epoch != active_epoch) {
      return false;
    }
    epoch_events.push_back(event);
    return true;
  }

  // 当前模拟活跃世代号
  ExecutionEpoch active_epoch{1};

  // 通过 postEvent 收到的事件列表
  std::vector<Event> posted_events;

  // 通过 postEventIfCurrent 接受的事件列表
  std::vector<Event> epoch_events;
};

// 具有双参数 (id, blackboard) 构造函数的测试状态类
class TwoArgState : public StateBase {
 public:
  // 使用状态标识与初始化黑板构造状态
  TwoArgState(const StateId& id, const Blackboard& init_params)
      : StateBase(id), speed(init_params.getOr<double>("speed", 1.0)) {}

  // 从初始化黑板读取的速度参数
  double speed{0.0};
};

// 具有单参数 (id) 构造函数的测试状态类
class OneArgState : public StateBase {
 public:
  // 仅使用状态标识构造状态
  explicit OneArgState(const StateId& id) : StateBase(id) {}
};

// 仅具有无参默认构造函数的测试状态类
class ZeroArgState : public StateBase {
 public:
  // 默认构造固定标识状态
  ZeroArgState() : StateBase("zero_arg_default") {}
};

// 自定义测试状态工厂
class CustomStateFactory : public IStateFactory {
 public:
  // 创建带指定前缀标识的状态实例
  std::shared_ptr<IState> create(const StateId& id,
                                 const Blackboard&) override {
    return std::make_shared<OneArgState>("custom:" + id);
  }
};

// 用于验证黑板对传统非强类型枚举存储与格式化的测试枚举
enum LegacyRobotMode {
  // 空闲模式
  LEGACY_MODE_IDLE = 0,
  // 巡检模式
  LEGACY_MODE_PATROL = 1
};

// 用于验证黑板对可隐式转换为 bool 的自定义类型无重载二义性
struct BoolConvertibleFlag {
  // 是否激活标志
  bool active{false};

  // 隐式布尔转换运算符
  operator bool() const { return active; }
};

// 用于验证 LambdaState::preemptable 对普通函数指针不退化为 bool 的测试函数（返回拒绝抢占）
bool alwaysDenyPreempt(const StateContext&) {
  return false;
}

// 用于验证 LambdaState::preemptable 对普通函数指针动态求值的测试函数（返回允许抢占）
bool alwaysAllowPreempt(const StateContext&) {
  return true;
}

// 用于验证 StateConfig C++14 复制列表初始化作为函数实参的辅助函数
Duration extractStateConfigTimeout(
    // 待提取超时字段的状态配置对象
    const StateConfig& cfg) {
  return cfg.timeout;
}

// 验证 SteadyClock 单调性与 MockClock 并发时间推进能力
TEST(M1FoundationTest, ClockSteadyAndMock) {
  SteadyClock steady;
  // 首次读取单调时钟时间点
  const TimePoint t1 = steady.now();
  // 第二次读取单调时钟时间点
  const TimePoint t2 = steady.now();
  EXPECT_GE(t2, t1);

  MockClock mock_clock(TimePoint(std::chrono::seconds(10)));
  EXPECT_EQ(mock_clock.now(), TimePoint(std::chrono::seconds(10)));
  mock_clock.advance(std::chrono::milliseconds(250));
  EXPECT_EQ(mock_clock.now(),
            TimePoint(std::chrono::seconds(10) + std::chrono::milliseconds(250)));
  mock_clock.setNow(TimePoint(std::chrono::seconds(42)));
  EXPECT_EQ(mock_clock.now(), TimePoint(std::chrono::seconds(42)));

  // 多线程并发推进与读取 MockClock
  std::vector<std::thread> workers;
  for (int i = 0; i < 4; ++i) {
    workers.emplace_back([&mock_clock]() {
      for (int j = 0; j < 100; ++j) {
        mock_clock.advance(std::chrono::milliseconds(1));
        (void)mock_clock.now();
      }
    });
  }
  for (std::size_t i = 0; i < workers.size(); ++i) {
    workers[i].join();
  }
  EXPECT_EQ(mock_clock.now(),
            TimePoint(std::chrono::seconds(42) + std::chrono::milliseconds(400)));
}

// 验证 NullLogger、ConsoleLogger 级别过滤与错误码文本转换
TEST(M1FoundationTest, LoggerAndTypes) {
  NullLogger null_logger;
  null_logger.debug("ignored");
  null_logger.info("ignored");
  null_logger.warn("ignored");
  null_logger.error("ignored");

  ConsoleLogger console_logger(LogLevel::Warn);
  EXPECT_EQ(console_logger.level(), LogLevel::Warn);
  console_logger.setLevel(LogLevel::Off);
  EXPECT_EQ(console_logger.level(), LogLevel::Off);
  console_logger.debug("filtered");
  console_logger.info("filtered");
  console_logger.warn("filtered");
  console_logger.error("filtered");

  EXPECT_STREQ(errorCodeToString(ErrorCode::Ok), "Ok");
  EXPECT_STREQ(errorCodeToString(ErrorCode::QueueFull), "QueueFull");
  EXPECT_STREQ(errorCodeToString(ErrorCode::PreemptRejected), "PreemptRejected");
  EXPECT_STREQ(builtin::kRootStateId, "root");
}

// 验证 CancelToken 与 CancelSource 的取消传播、异常隔离与防死锁行为
TEST(M1FoundationTest, CancelTokenLifecycleAndIsolation) {
  CancelToken empty_token;
  EXPECT_FALSE(empty_token.isCancelled());
  EXPECT_EQ(empty_token.epoch(), static_cast<ExecutionEpoch>(0));
  empty_token.onCancel([]() {});

  CancelSource source(77);
  CancelToken token = source.token();
  EXPECT_FALSE(token.isCancelled());
  EXPECT_EQ(token.epoch(), static_cast<ExecutionEpoch>(77));

  std::atomic<int> normal_hits{0};
  std::atomic<bool> reentrant_checked{false};

  // 第一个回调故意抛出异常，验证异常隔离
  token.onCancel([]() { throw std::runtime_error("callback boom"); });

  // 第二个回调在内部查询令牌并再次注册回调，验证无死锁
  token.onCancel([&token, &normal_hits, &reentrant_checked]() {
    ++normal_hits;
    reentrant_checked.store(token.isCancelled());
    token.onCancel([&normal_hits]() { ++normal_hits; });
  });

  source.cancel();
  // 幂等再次调用不应重复触发先前队列中的回调
  source.cancel();

  EXPECT_TRUE(source.isCancelled());
  EXPECT_TRUE(token.isCancelled());
  EXPECT_EQ(normal_hits.load(), 2);
  EXPECT_TRUE(reentrant_checked.load());

  // 已取消后再注册异常回调也应被安全隔离且立即执行普通回调
  int post_cancel_hits = 0;
  token.onCancel([]() { throw std::runtime_error("post cancel boom"); });
  token.onCancel([&post_cancel_hits]() { ++post_cancel_hits; });
  EXPECT_EQ(post_cancel_hits, 1);
}

// 验证 Blackboard 作用域继承、遮蔽、订阅重入与并发读写安全
TEST(M1FoundationTest, BlackboardScopingSerializationAndReentrancy) {
  std::shared_ptr<Blackboard> root = Blackboard::createRoot();
  std::shared_ptr<Blackboard> child = root->createChildScope();
  std::shared_ptr<Blackboard> grandchild = child->createChildScope();

  root->set<int>("shared_count", 10);
  root->set<std::string>("robot_name", "rover_01");
  child->set<int>("shared_count", 25);
  // 子作用域以不同类型遮蔽父键时，不应回退读取父作用域的旧类型
  child->set<std::string>("typed_key", "shadow_str");
  root->set<int>("typed_key", 99);

  // 接收黑板整型查询结果
  int out_int = 0;
  EXPECT_TRUE(grandchild->tryGet<int>("shared_count", out_int));
  EXPECT_EQ(out_int, 25);
  EXPECT_EQ(root->getOr<int>("shared_count", -1), 10);

  EXPECT_TRUE(child->has("typed_key"));
  EXPECT_FALSE(child->hasType<int>("typed_key"));
  EXPECT_FALSE(child->tryGet<int>("typed_key", out_int));
  EXPECT_EQ(child->getOr<int>("typed_key", 123), 123);

  EXPECT_THROW(child->get<int>("missing_key"), std::runtime_error);
  EXPECT_THROW(child->get<int>("typed_key"), std::runtime_error);

  // 通过孙黑板写入全局根黑板
  grandchild->setGlobal<bool>("estop_latched", true);
  EXPECT_TRUE(root->get<bool>("estop_latched"));

  // 验证键列表、局部擦除与清空
  const std::vector<std::string> child_only_keys = child->keys(false);
  EXPECT_EQ(child_only_keys.size(), static_cast<std::size_t>(2));
  EXPECT_TRUE(child->erase("shared_count"));
  EXPECT_EQ(child->get<int>("shared_count"), 10);
  child->clearLocal();
  EXPECT_EQ(child->get<int>("typed_key"), 99);

  // 验证回调重入安全：在 ChangeCallback 内读取、写入与取消订阅
  Blackboard::SubscriptionId sub_id = 0;
  int callback_count = 0;
  sub_id = root->subscribe("battery_pct",
                           [&root, &sub_id, &callback_count](
                               const std::string& key) {
                             ++callback_count;
                             // 从黑板读取的当前电量百分比
                             const double pct = root->getOr<double>(key, 0.0);
                             root->set<bool>("low_battery", pct < 20.0);
                             root->unsubscribe(sub_id);
                           });
  EXPECT_NE(sub_id, static_cast<Blackboard::SubscriptionId>(0));
  root->set<double>("battery_pct", 15.5);
  root->set<double>("battery_pct", 12.0);
  EXPECT_EQ(callback_count, 1);
  EXPECT_TRUE(root->get<bool>("low_battery"));

  // 验证自定义序列化器与内置类型摘要导出
  Blackboard::registerSerializer<TestPose>([](const TestPose& p) {
    return "(" + std::to_string(static_cast<int>(p.x)) + "," +
           std::to_string(static_cast<int>(p.y)) + ")";
  });
  root->set<TestPose>("pose", TestPose{3.0, 4.0});
  root->set<const char*>("mode", "auto");
  root->set<UnregisteredTag>("tag", UnregisteredTag{7});
  const std::unordered_map<std::string, std::string> summary =
      root->dumpSummary();
  EXPECT_EQ(summary.at("pose"), "(3,4)");
  EXPECT_EQ(summary.at("mode"), "auto");
  EXPECT_EQ(summary.at("estop_latched"), "true");
  EXPECT_EQ(summary.at("robot_name"), "rover_01");
  EXPECT_FALSE(summary.at("tag").empty());

  // 多线程并发读写黑板
  std::vector<std::thread> threads;
  for (int t = 0; t < 4; ++t) {
    threads.emplace_back([&root, &child, t]() {
      for (int iter = 0; iter < 100; ++iter) {
        root->set<int>("counter", t * 100 + iter);
        (void)child->getOr<int>("counter", 0);
      }
    });
  }
  for (std::size_t i = 0; i < threads.size(); ++i) {
    threads[i].join();
  }
}

// 验证 Event 与 StateContext（含 MockStateContextSink 与过期 weak_ptr 隔离）
TEST(M1FoundationTest, EventAndStateContext) {
  std::shared_ptr<Blackboard> payload = Blackboard::createRoot();
  payload->set<int>("target_wp", 5);
  Event ev = Event::make("ev.go", EventPriority::High, "test_src", payload);
  EXPECT_EQ(ev.id, "ev.go");
  EXPECT_EQ(ev.priority, EventPriority::High);
  EXPECT_EQ(ev.source, "test_src");
  EXPECT_EQ(ev.payload->get<int>("target_wp"), 5);

  std::shared_ptr<MockStateContextSink> sink =
      std::make_shared<MockStateContextSink>();
  sink->active_epoch = 42;
  std::shared_ptr<Blackboard> root_bb = Blackboard::createRoot();
  std::shared_ptr<Blackboard> local_bb = root_bb->createChildScope();
  std::shared_ptr<MockClock> clock =
      std::make_shared<MockClock>(TimePoint(std::chrono::seconds(100)));
  CancelSource cancel_src(42);
  std::shared_ptr<const Event> trig = std::make_shared<Event>(ev);

  StateContextInit init;
  init.sink = sink;
  init.root_blackboard = root_bb;
  init.local_blackboard = local_bb;
  init.cancel_token = cancel_src.token();
  init.epoch = 42;
  init.state_id = "patrol/moving";
  init.active_state_path = {"root", "patrol", "patrol/moving"};
  init.trigger_event = trig;
  init.enter_time = TimePoint(std::chrono::seconds(100));
  init.clock = clock;

  StateContext ctx(init);
  clock->advance(std::chrono::seconds(3));

  EXPECT_EQ(ctx.epoch(), static_cast<ExecutionEpoch>(42));
  EXPECT_EQ(ctx.stateId(), "patrol/moving");
  EXPECT_EQ(ctx.activeStatePath().size(), static_cast<std::size_t>(3));
  ASSERT_NE(ctx.triggerEvent(), nullptr);
  EXPECT_EQ(ctx.triggerEvent()->id, "ev.go");
  EXPECT_EQ(ctx.timeInState(), std::chrono::seconds(3));
  EXPECT_FALSE(ctx.cancelToken().isCancelled());

  // 验证跨世代防串扰投递
  EXPECT_EQ(ctx.postEvent("ev.local_done", EventPriority::Normal), ErrorCode::Ok);
  EXPECT_TRUE(ctx.postEventIfCurrent(42, "ev.valid_epoch", EventPriority::High));
  EXPECT_FALSE(ctx.postEventIfCurrent(41, "ev.stale_epoch", EventPriority::High));
  ASSERT_EQ(sink->posted_events.size(), static_cast<std::size_t>(1));
  EXPECT_EQ(sink->posted_events[0].source, "state:patrol/moving");
  EXPECT_NE(sink->posted_events[0].timestamp, TimePoint());
  ASSERT_EQ(sink->epoch_events.size(), static_cast<std::size_t>(1));
  EXPECT_EQ(sink->epoch_events[0].id, "ev.valid_epoch");

  // 即使自定义接收端认可零世代，上下文也应在投递前拒绝
  sink->active_epoch = 0;
  EXPECT_FALSE(ctx.postEventIfCurrent(0, ev));
  EXPECT_FALSE(ctx.postEventIfCurrent(0, "ev.zero_epoch"));
  EXPECT_EQ(sink->epoch_events.size(), 1u);

  // 销毁接收端后，拷贝出的上下文应安全返回 NotStarted / false
  StateContext copied_ctx = ctx;
  sink.reset();
  EXPECT_EQ(copied_ctx.postEvent("ev.after_stop"), ErrorCode::NotStarted);
  EXPECT_FALSE(copied_ctx.postEventIfCurrent(42, "ev.after_stop"));

  // 默认构造上下文应自带有效黑板、时钟与空日志器
  StateContext default_ctx;
  default_ctx.blackboard().set<int>("x", 7);
  EXPECT_EQ(default_ctx.localBlackboard().get<int>("x"), 7);
  default_ctx.logger().info("default logger safe");
}

// 验证 StateBase、CompositeState、LambdaState、TransitionRule 与 Hooks 结构体
TEST(M1FoundationTest, StatesLambdaTransitionsAndHooks) {
  CompositeState composite("patrol", "patrol/moving", HistoryMode::Deep);
  EXPECT_TRUE(composite.isComposite());
  EXPECT_EQ(composite.initialChild(), "patrol/moving");
  EXPECT_EQ(composite.historyMode(), HistoryMode::Deep);

  LambdaState lambda("worker");
  // 状态进入回调触发计数
  int enter_count = 0;
  // 状态退出回调触发计数
  int exit_count = 0;
  lambda.onEnter([&enter_count](StateContext&) { ++enter_count; })
      .onUpdate([](StateContext&, Duration) { return UpdateResult::Succeeded; })
      .onExit([&exit_count](StateContext&) { ++exit_count; })
      .preemptable(false)
      .onPreemptRequested([](StateContext&, const std::string&) {
        return PreemptAck::AsyncCleanup;
      })
      .onPreemptUpdate([](StateContext&, Duration) {
        return PreemptCleanupStatus::InProgress;
      });

  StateContext ctx;
  EXPECT_FALSE(lambda.isComposite());
  EXPECT_FALSE(lambda.isPreemptable(ctx));
  lambda.onEnter(ctx);
  EXPECT_EQ(lambda.onUpdate(ctx, Duration::zero()), UpdateResult::Succeeded);
  EXPECT_EQ(lambda.onPreemptRequested(ctx, "charge"), PreemptAck::AsyncCleanup);
  EXPECT_EQ(lambda.onPreemptUpdate(ctx, Duration::zero()),
            PreemptCleanupStatus::InProgress);
  lambda.onExit(ctx);
  EXPECT_EQ(enter_count, 1);
  EXPECT_EQ(exit_count, 1);

  // 验证 C++14 花括号构造结构体
  TransitionRule rule{"idle", "ev.start", "patrol", TransitionKind::External};
  EXPECT_EQ(rule.from, "idle");
  EXPECT_EQ(rule.kind, TransitionKind::External);

  StateConfig cfg{std::chrono::seconds(2), std::chrono::seconds(4), false};
  EXPECT_EQ(cfg.timeout, std::chrono::seconds(2));
  EXPECT_FALSE(cfg.isolate_local_blackboard);

  InterceptDecision decision{false, "interlock active"};
  EXPECT_FALSE(decision.allow);
  EXPECT_EQ(decision.reject_reason, "interlock active");

  TransitionRecord rec{"idle", "patrol", "ev.start", "ok", TimePoint(), true};
  EXPECT_TRUE(rec.accepted);
}

// 验证 TaskRegistry 的 C++14 SFINAE 三种构造签名与工厂管理功能
TEST(M1FoundationTest, TaskRegistrySfinaeAndFactories) {
  TaskRegistry registry;
  registry.registerStateType<TwoArgState>("two_arg");
  registry.registerStateType<OneArgState>("one_arg");
  registry.registerStateType<ZeroArgState>("zero_arg");
  registry.registerFactory("custom", std::make_shared<CustomStateFactory>());

  EXPECT_TRUE(registry.hasType("two_arg"));
  EXPECT_EQ(registry.registeredTypes().size(), static_cast<std::size_t>(4));

  std::shared_ptr<Blackboard> params = Blackboard::createRoot();
  params->set<double>("speed", 2.5);

  std::shared_ptr<IState> s2 =
      registry.instantiate("two_arg", "move_fast", *params);
  ASSERT_NE(s2, nullptr);
  EXPECT_EQ(s2->id(), "move_fast");
  std::shared_ptr<TwoArgState> typed_s2 =
      std::dynamic_pointer_cast<TwoArgState>(s2);
  ASSERT_NE(typed_s2, nullptr);
  EXPECT_DOUBLE_EQ(typed_s2->speed, 2.5);

  std::shared_ptr<IState> s1 =
      registry.instantiate("one_arg", "simple_task", *params);
  ASSERT_NE(s1, nullptr);
  EXPECT_EQ(s1->id(), "simple_task");

  std::shared_ptr<IState> s0 =
      registry.instantiate("zero_arg", "ignored_id", *params);
  ASSERT_NE(s0, nullptr);
  EXPECT_EQ(s0->id(), "zero_arg_default");

  std::shared_ptr<IState> sc =
      registry.instantiate("custom", "task_a", *params);
  ASSERT_NE(sc, nullptr);
  EXPECT_EQ(sc->id(), "custom:task_a");

  EXPECT_EQ(registry.instantiate("unknown", "x", *params), nullptr);
  EXPECT_TRUE(registry.unregisterFactory("zero_arg"));
  EXPECT_FALSE(registry.hasType("zero_arg"));
}

// 验证 MermaidExporter 与 DotExporter 在嵌套复合状态、全局规则与空快照下的渲染
TEST(M1FoundationTest, VisualizersMermaidAndDot) {
  MermaidExporter mermaid;
  DotExporter dot;

  // 空快照应生成合法头部
  GraphSnapshot empty_snapshot;
  EXPECT_NE(mermaid.exportGraph(empty_snapshot).find("stateDiagram-v2"),
            std::string::npos);
  EXPECT_NE(dot.exportGraph(empty_snapshot).find("digraph"), std::string::npos);

  GraphSnapshot snap;
  snap.machine_name = "robot_sm";
  snap.initial_state = "idle";
  snap.active_path = {"root", "patrol", "patrol/moving"};
  snap.states.push_back(GraphStateInfo("idle", builtin::kRootStateId));
  snap.states.push_back(GraphStateInfo("patrol", builtin::kRootStateId, true,
                                       "patrol/moving", HistoryMode::Deep));
  snap.states.push_back(
      GraphStateInfo("patrol/moving", "patrol", false, "", HistoryMode::None, true));
  snap.states.push_back(GraphStateInfo("patrol/inspect", "patrol"));
  snap.states.push_back(GraphStateInfo("estop", builtin::kRootStateId));

  snap.transitions.push_back(
      GraphTransitionInfo("idle", "ev.start", "patrol", TransitionKind::External));
  snap.transitions.push_back(GraphTransitionInfo("patrol/moving", "ev.tick_param",
                                                 "", TransitionKind::Internal));
  snap.transitions.push_back(
      GraphTransitionInfo("*", "ev.estop", "estop", TransitionKind::External));

  // 导出 Mermaid 文本结果
  const std::string mmd_text = mermaid.exportGraph(snap);
  EXPECT_NE(mmd_text.find("stateDiagram-v2"), std::string::npos);
  EXPECT_NE(mmd_text.find("[H*]"), std::string::npos);
  EXPECT_NE(mmd_text.find("__global__"), std::string::npos);
  EXPECT_NE(mmd_text.find("[internal]"), std::string::npos);
  EXPECT_NE(mmd_text.find("classDef active_state"), std::string::npos);

  // 导出 Graphviz DOT 文本结果
  const std::string dot_text = dot.exportGraph(snap);
  EXPECT_NE(dot_text.find("digraph \"robot_sm\""), std::string::npos);
  EXPECT_NE(dot_text.find("subgraph \"cluster_"), std::string::npos);
  EXPECT_NE(dot_text.find("[Deep]"), std::string::npos);
  EXPECT_NE(dot_text.find("__global__"), std::string::npos);
  EXPECT_NE(dot_text.find("style=dashed"), std::string::npos);
  EXPECT_NE(dot_text.find("#28a745"), std::string::npos);

  // 用户节点占用入口和通配节点的默认名称时，边仍应连接不同节点
  GraphSnapshot collisions;
  collisions.states = {{"__start__"}, {"__start___"}, {"__global__"}};
  collisions.initial_state = "__start__";
  collisions.transitions = {{"*", "ev.stop", "__global__"}};
  // 检查自动节点名称连续冲突时仍能分配唯一标识
  const auto graph = dot.exportGraph(collisions);
  EXPECT_NE(graph.find("\"__start____\" -> \"__start__\""), std::string::npos);
  EXPECT_NE(graph.find("\"__global___\" -> \"__global__\""), std::string::npos);
}

// 回归测试：验证黑板对指针、字符数组、nullptr_t、传统枚举及引用模板实参的编译与运行安全性
TEST(M1FoundationTest, BlackboardDefaultFormattingAndTypeSafetyRegression) {
  // 根黑板实例
  std::shared_ptr<Blackboard> root = Blackboard::createRoot();
  // 子作用域黑板实例
  std::shared_ptr<Blackboard> child = root->createChildScope();
  // 孙作用域黑板实例
  std::shared_ptr<Blackboard> grandchild = child->createChildScope();

  // 覆盖可变 char[] / char*（含非空与空指针）
  char mutable_buf[] = "hello_buf";
  // 指向可变字符缓冲区的指针
  char* mutable_ptr = mutable_buf;
  // 空字符指针
  char* null_char_ptr = nullptr;
  root->set("c_buf", mutable_buf);
  root->set("c_ptr", mutable_ptr);
  root->set("null_c_ptr", null_char_ptr);
  root->set<const char*>("null_const_c_ptr", nullptr);

  // 覆盖 int*、const int*、void* 与 std::nullptr_t
  int sample_value = 42;
  // 可变整型指针
  int* int_ptr = &sample_value;
  // 常量整型指针
  const int* const_int_ptr = &sample_value;
  // 无类型通用指针
  void* void_ptr = &sample_value;
  root->set("int_ptr", int_ptr);
  root->set("const_int_ptr", const_int_ptr);
  root->set("void_ptr", void_ptr);
  root->set("null_ptr", nullptr);

  // 覆盖非强类型枚举与带 operator bool() 的自定义类型
  root->set("legacy_enum", LEGACY_MODE_PATROL);
  root->set("bool_conv", BoolConvertibleFlag{true});

  EXPECT_TRUE(root->hasType<char*>("c_buf"));
  EXPECT_EQ(root->get<int*>("int_ptr"), &sample_value);
  EXPECT_EQ(root->get<const int*>("const_int_ptr"), &sample_value);
  EXPECT_EQ(root->get<void*>("void_ptr"), &sample_value);
  EXPECT_EQ(root->get<std::nullptr_t>("null_ptr"), nullptr);
  EXPECT_EQ(root->get<LegacyRobotMode>("legacy_enum"), LEGACY_MODE_PATROL);

  // 根黑板调试摘要映射
  const std::unordered_map<std::string, std::string> summary =
      root->dumpSummary();
  EXPECT_EQ(summary.at("c_buf"), "hello_buf");
  EXPECT_EQ(summary.at("c_ptr"), "hello_buf");
  EXPECT_EQ(summary.at("null_c_ptr"), "<null>");
  EXPECT_EQ(summary.at("null_const_c_ptr"), "<null>");
  EXPECT_EQ(summary.at("null_ptr"), "<null>");
  EXPECT_FALSE(summary.at("int_ptr").empty());
  EXPECT_FALSE(summary.at("const_int_ptr").empty());
  EXPECT_FALSE(summary.at("void_ptr").empty());
  EXPECT_FALSE(summary.at("legacy_enum").empty());
  EXPECT_FALSE(summary.at("bool_conv").empty());

  // 覆盖显式引用模板实参 getOr<const std::string&> / get<const std::string&> 防止返回悬空引用
  root->set<std::string>("robot_label", "rover_02");
  // 命中键值时的返回值副本
  const std::string hit_label =
      root->getOr<const std::string&>("robot_label", "fallback_label");
  // 未命中键值时的默认值副本
  const std::string miss_label =
      root->getOr<const std::string&>("missing_label", "fallback_label");
  // 严格读取显式引用类型返回值副本
  const std::string strict_label = root->get<const std::string&>("robot_label");
  // 推导字符串字面量默认参数测试结果
  const std::string cstr_miss = root->getOr("absent_cstr", "abc");
  EXPECT_EQ(hit_label, "rover_02");
  EXPECT_EQ(miss_label, "fallback_label");
  EXPECT_EQ(strict_label, "rover_02");
  EXPECT_EQ(cstr_miss, "abc");

  // 覆盖显式引用模板实参 setGlobal<int&> 写入根黑板
  int source_counter = 314;
  grandchild->setGlobal<int&>("global_ref_int", source_counter);
  EXPECT_EQ(root->get<int>("global_ref_int"), 314);

  // 显式传入左值引用时，两个写入接口均应保留调用方的所有权
  auto local_ptr = std::make_shared<int>(7);
  // 通过子作用域写入根黑板的共享值
  auto global_ptr = std::make_shared<int>(8);
  grandchild->set<std::shared_ptr<int>&>("local_ptr", local_ptr);
  grandchild->setGlobal<std::shared_ptr<int>&>("global_ptr", global_ptr);
  EXPECT_NE(local_ptr, nullptr);
  EXPECT_NE(global_ptr, nullptr);
  EXPECT_EQ(grandchild->get<std::shared_ptr<int>>("local_ptr"), local_ptr);
  EXPECT_EQ(root->get<std::shared_ptr<int>>("global_ptr"), global_ptr);
}

// 覆盖、删除或清空条目时，用户对象的析构逻辑可以重入查询同一容器
TEST(M1FoundationTest, ReentrantDestructionAfterRemoval) {
  // 记录旧值析构时键是否仍可见
  std::vector<bool> visible;
  // 被删除器重入访问的黑板
  auto board = Blackboard::createRoot();
  // 在最后一份所有权释放时查询黑板
  auto make_value = [&]() {
    return std::shared_ptr<void>(nullptr, [&](void*) {
      visible.push_back(board->has("key"));
    });
  };
  board->set("key", make_value());
  board->set("key", make_value());
  EXPECT_TRUE(board->erase("key"));
  board->set("key", make_value());
  board->clearLocal();
  EXPECT_EQ(visible, (std::vector<bool>{true, false, false}));

  // 注销订阅时释放回调捕获的最后一份所有权
  const auto sub = board->subscribe("key", [value = make_value()](const std::string&) {
    (void)value;
  });
  board->unsubscribe(sub);
  EXPECT_EQ(visible.size(), 4u);

  // 被工厂删除器重入查询的注册表
  TaskRegistry registry;
  // 在工厂释放时检查新注册内容是否可见
  auto make_factory = [&]() {
    return std::shared_ptr<IStateFactory>(new CustomStateFactory, [&](IStateFactory* ptr) {
      delete ptr;
      visible.push_back(registry.hasType("task"));
    });
  };
  visible.clear();
  registry.registerFactory("task", make_factory());
  registry.registerFactory("task", make_factory());
  EXPECT_TRUE(registry.unregisterFactory("task"));
  EXPECT_EQ(visible, (std::vector<bool>{true, false}));
}

// 回归测试：验证 LambdaState::preemptable 全形式重载解析与 StateConfig C++14 复制列表初始化
TEST(M1FoundationTest, LambdaStatePreemptableAndStateConfigInitRegression) {
  // 状态上下文实例
  StateContext ctx;

  // 纯布尔值 true / false 重载
  LambdaState ls_bool_true("ls_bool_true");
  ls_bool_true.preemptable(true);
  EXPECT_TRUE(ls_bool_true.isPreemptable(ctx));

  // 固定不可抢占测试状态
  LambdaState ls_bool_false("ls_bool_false");
  ls_bool_false.preemptable(false);
  EXPECT_FALSE(ls_bool_false.isPreemptable(ctx));

  // 无捕获（stateless）lambda 不得产生 PreemptCheckFn 与 bool 之间的二义性
  LambdaState ls_stateless("ls_stateless");
  ls_stateless.preemptable([](const StateContext& c) {
    return c.blackboard().getOr<bool>("allow_preempt", false);
  });
  EXPECT_FALSE(ls_stateless.isPreemptable(ctx));
  ctx.blackboard().set<bool>("allow_preempt", true);
  EXPECT_TRUE(ls_stateless.isPreemptable(ctx));

  // 普通函数指针（&fn 与衰变 fn）不得被 bool 重载静默劫持为 true
  LambdaState ls_fn_deny("ls_fn_deny");
  ls_fn_deny.preemptable(&alwaysDenyPreempt);
  EXPECT_FALSE(ls_fn_deny.isPreemptable(ctx));

  // 函数名隐式衰变为函数指针的测试状态
  LambdaState ls_fn_decay("ls_fn_decay");
  ls_fn_decay.preemptable(alwaysDenyPreempt);
  EXPECT_FALSE(ls_fn_decay.isPreemptable(ctx));

  // 允许抢占函数指针测试状态
  LambdaState ls_fn_allow("ls_fn_allow");
  ls_fn_allow.preemptable(&alwaysAllowPreempt);
  EXPECT_TRUE(ls_fn_allow.isPreemptable(ctx));

  // nullptr 应解析为置空 PreemptCheckFn 并回退到 StateBase 默认行为（允许抢占）
  LambdaState ls_nullptr("ls_nullptr");
  ls_nullptr.preemptable(false);
  EXPECT_FALSE(ls_nullptr.isPreemptable(ctx));
  ls_nullptr.preemptable(nullptr);
  EXPECT_TRUE(ls_nullptr.isPreemptable(ctx));

  // StateConfig C++14 复制列表初始化（= {...} 与函数实参 {...}）
  StateConfig cfg_one = {std::chrono::seconds(2)};
  EXPECT_EQ(cfg_one.timeout, std::chrono::seconds(2));
  EXPECT_EQ(cfg_one.preempt_timeout, std::chrono::seconds(5));
  EXPECT_TRUE(cfg_one.isolate_local_blackboard);

  // 双参数复制列表初始化配置
  StateConfig cfg_two = {std::chrono::seconds(3), std::chrono::seconds(8)};
  EXPECT_EQ(cfg_two.timeout, std::chrono::seconds(3));
  EXPECT_EQ(cfg_two.preempt_timeout, std::chrono::seconds(8));
  EXPECT_TRUE(cfg_two.isolate_local_blackboard);

  // 三参数复制列表初始化配置
  StateConfig cfg_three = {std::chrono::seconds(4), std::chrono::seconds(9),
                           false};
  EXPECT_EQ(cfg_three.timeout, std::chrono::seconds(4));
  EXPECT_EQ(cfg_three.preempt_timeout, std::chrono::seconds(9));
  EXPECT_FALSE(cfg_three.isolate_local_blackboard);

  EXPECT_EQ(extractStateConfigTimeout({std::chrono::seconds(6)}),
            std::chrono::seconds(6));
}

// 回归测试：验证 Mermaid 多行描述换行清洗与 DOT 复合状态簇锚点及 lhead/ltail 边绑定
TEST(M1FoundationTest, VisualizerMermaidNewlineAndDotClusterAnchorRegression) {
  // 分层状态机图快照对象
  GraphSnapshot snap;
  snap.machine_name = "hsm_visual_test";
  snap.initial_state = "patrol";

  snap.states.push_back(GraphStateInfo("idle", builtin::kRootStateId));
  snap.states.push_back(GraphStateInfo("patrol", builtin::kRootStateId, true,
                                       "patrol/moving", HistoryMode::Deep));
  snap.states.push_back(GraphStateInfo("patrol/moving", "patrol", true,
                                       "patrol/moving/nav", HistoryMode::Shallow));
  snap.states.push_back(GraphStateInfo("patrol/moving/nav", "patrol/moving"));
  snap.states.push_back(GraphStateInfo("patrol/inspect", "patrol"));
  snap.states.push_back(
      GraphStateInfo("empty_comp", builtin::kRootStateId, true));
  snap.states.push_back(GraphStateInfo("estop", builtin::kRootStateId));

  // 包含 \n、\r\n、\r 的多行描述与复合状态进出边
  snap.transitions.push_back(GraphTransitionInfo(
      "idle", "ev.start", "patrol", TransitionKind::External, "line1\nline2"));
  snap.transitions.push_back(GraphTransitionInfo(
      "patrol", "ev.stop", "estop", TransitionKind::External, "crlf1\r\ncrlf2"));
  snap.transitions.push_back(GraphTransitionInfo(
      "patrol", "ev.local_inspect", "patrol/inspect", TransitionKind::Local));
  snap.transitions.push_back(GraphTransitionInfo(
      "patrol/moving/nav", "ev.up", "patrol", TransitionKind::External));
  snap.transitions.push_back(GraphTransitionInfo(
      "patrol", "ev.self_internal", "", TransitionKind::Internal, "cr1\rcr2"));
  snap.transitions.push_back(GraphTransitionInfo(
      "patrol", "ev.go_empty", "empty_comp", TransitionKind::External));
  snap.transitions.push_back(GraphTransitionInfo(
      "empty_comp", "ev.leave_empty", "idle", TransitionKind::External));
  snap.transitions.push_back(GraphTransitionInfo(
      "*", "ev.resume", "patrol", TransitionKind::External));

  // 验证 Mermaid 清洗所有 \r 与 \n，每条转移边保持单行合法语法
  MermaidExporter mermaid;
  // Mermaid 导出文本
  const std::string mmd_text = mermaid.exportGraph(snap);
  EXPECT_EQ(mmd_text.find('\r'), std::string::npos);
  EXPECT_NE(mmd_text.find("ev.start (line1 line2)"), std::string::npos);
  EXPECT_NE(mmd_text.find("ev.stop (crlf1 crlf2)"), std::string::npos);
  EXPECT_NE(mmd_text.find("ev.self_internal [internal] (cr1 cr2)"),
            std::string::npos);

  // Mermaid 文本按行解析流
  std::istringstream mmd_stream(mmd_text);
  // 当前读取的 Mermaid 文本行
  std::string mmd_line;
  // 是否匹配到起点边标志
  bool found_start_edge = false;
  // 是否匹配到停止边标志
  bool found_stop_edge = false;
  while (std::getline(mmd_stream, mmd_line)) {
    if (mmd_line.find("ev.start") != std::string::npos) {
      found_start_edge = true;
      EXPECT_NE(mmd_line.find("-->"), std::string::npos);
      EXPECT_NE(mmd_line.find("(line1 line2)"), std::string::npos);
    }
    if (mmd_line.find("ev.stop") != std::string::npos) {
      found_stop_edge = true;
      EXPECT_NE(mmd_line.find("-->"), std::string::npos);
      EXPECT_NE(mmd_line.find("(crlf1 crlf2)"), std::string::npos);
    }
  }
  EXPECT_TRUE(found_start_edge);
  EXPECT_TRUE(found_stop_edge);

  // 验证 DOT 使用簇内隐形锚点与 lhead/ltail，不生成簇外孤立复合节点
  DotExporter dot;
  // DOT 导出文本
  const std::string dot_text = dot.exportGraph(snap);
  EXPECT_NE(dot_text.find("compound=true;"), std::string::npos);
  EXPECT_NE(dot_text.find("subgraph \"cluster_patrol\""), std::string::npos);
  EXPECT_NE(dot_text.find("subgraph \"cluster_patrol_moving\""),
            std::string::npos);
  EXPECT_NE(dot_text.find("subgraph \"cluster_empty_comp\""), std::string::npos);
  EXPECT_NE(dot_text.find("__anchor_patrol"), std::string::npos);
  EXPECT_NE(dot_text.find("__anchor_patrol_moving"), std::string::npos);
  EXPECT_NE(dot_text.find("__anchor_empty_comp"), std::string::npos);
  EXPECT_NE(dot_text.find("lhead=\"cluster_patrol\""), std::string::npos);
  EXPECT_NE(dot_text.find("ltail=\"cluster_patrol\""), std::string::npos);
  EXPECT_NE(dot_text.find("lhead=\"cluster_patrol_moving\""),
            std::string::npos);
  EXPECT_NE(dot_text.find("lhead=\"cluster_empty_comp\""), std::string::npos);
  EXPECT_NE(dot_text.find("ltail=\"cluster_empty_comp\""), std::string::npos);

  // 确保原始复合状态名未作为独立节点或裸边端点输出
  EXPECT_EQ(dot_text.find("\"patrol\" ->"), std::string::npos);
  EXPECT_EQ(dot_text.find("-> \"patrol\""), std::string::npos);
  EXPECT_EQ(dot_text.find("\"patrol/moving\" ->"), std::string::npos);
  EXPECT_EQ(dot_text.find("-> \"patrol/moving\""), std::string::npos);
  EXPECT_EQ(dot_text.find("\"empty_comp\" ->"), std::string::npos);
  EXPECT_EQ(dot_text.find("-> \"empty_comp\""), std::string::npos);

  // 验证同簇内局部/父子边不误加越界 ltail/lhead
  std::istringstream dot_stream(dot_text);
  // 当前读取的 DOT 文本行
  std::string dot_line;
  while (std::getline(dot_stream, dot_line)) {
    if (dot_line.find("ev.local_inspect") != std::string::npos) {
      EXPECT_EQ(dot_line.find("ltail="), std::string::npos);
    }
    if (dot_line.find("ev.up") != std::string::npos) {
      EXPECT_EQ(dot_line.find("lhead="), std::string::npos);
    }
    if (dot_line.find("ev.self_internal") != std::string::npos) {
      EXPECT_EQ(dot_line.find("ltail="), std::string::npos);
      EXPECT_EQ(dot_line.find("lhead="), std::string::npos);
    }
  }
}

// 验证黑板订阅者互操作、空回调、局部摘要与注册表空参及常量上下文边界
TEST(M1FoundationTest, BlackboardVisualizerRegistryAndContextEdgeGaps) {
  // 验证黑板空回调订阅、空序列化器及订阅回调内退订/新增其他订阅者
  std::shared_ptr<Blackboard> root = Blackboard::createRoot();
  EXPECT_EQ(root->subscribe("k", nullptr),
            static_cast<Blackboard::SubscriptionId>(0));
  Blackboard::registerSerializer<int>(nullptr);

  // 第二订阅者触发次数
  int sub2_calls = 0;
  // 第三订阅者触发次数
  int sub3_calls = 0;
  // 第二订阅者句柄
  Blackboard::SubscriptionId id2 = 0;
  // 第三订阅者句柄
  Blackboard::SubscriptionId id3 = 0;
  root->subscribe("k", [&root, &id2, &id3, &sub3_calls](const std::string&) {
    root->unsubscribe(id2);
    id3 = root->subscribe("k", [&sub3_calls](const std::string&) {
      ++sub3_calls;
    });
  });
  id2 = root->subscribe("k", [&sub2_calls](const std::string&) {
    ++sub2_calls;
  });

  root->set<int>("k", 1);
  EXPECT_EQ(sub2_calls, 1);
  EXPECT_EQ(sub3_calls, 0);

  root->set<int>("k", 2);
  EXPECT_EQ(sub2_calls, 1);
  EXPECT_EQ(sub3_calls, 1);
  EXPECT_NE(id3, static_cast<Blackboard::SubscriptionId>(0));

  // 验证子黑板仅导出局部摘要时不包含父作用域键值
  std::shared_ptr<Blackboard> child = root->createChildScope();
  child->set<std::string>("k", "shadow");
  // 仅包含子作用域键值的局部摘要表
  const std::unordered_map<std::string, std::string> local_only =
      child->dumpSummary(false);
  EXPECT_EQ(local_only.size(), static_cast<std::size_t>(1));
  EXPECT_EQ(local_only.at("k"), "shadow");

  // 验证 TaskRegistry 对空类型名、空工厂与重复注销的安全处理
  TaskRegistry registry;
  registry.registerFactory(
      "", std::make_shared<detail::TypedStateFactory<StateBase>>());
  registry.registerFactory("null_type", nullptr);
  EXPECT_FALSE(registry.hasType(""));
  EXPECT_FALSE(registry.hasType("null_type"));
  EXPECT_FALSE(registry.unregisterFactory("null_type"));
  registry.registerStateType<StateBase>("dup_type");
  registry.registerStateType<StateBase>("dup_type");
  EXPECT_EQ(registry.registeredTypes().size(), static_cast<std::size_t>(1));

  // 验证 StateContext 保留已有非零时间戳事件以及 const 重载与 LambdaState 默认清理返回
  std::shared_ptr<MockStateContextSink> sink =
      std::make_shared<MockStateContextSink>();
  sink->active_epoch = 11;
  StateContextInit init;
  init.sink = sink;
  init.epoch = 11;
  StateContext ctx(init);
  // 只读状态上下文引用
  const StateContext& const_ctx = ctx;
  (void)const_ctx.localBlackboard();

  Event stamped = Event::make("ev.stamped");
  stamped.timestamp = TimePoint(std::chrono::seconds(77));
  EXPECT_EQ(ctx.postEvent(stamped), ErrorCode::Ok);
  EXPECT_TRUE(ctx.postEventIfCurrent(11, stamped));
  ASSERT_EQ(sink->posted_events.size(), static_cast<std::size_t>(1));
  EXPECT_EQ(sink->posted_events[0].timestamp,
            TimePoint(std::chrono::seconds(77)));
  ASSERT_EQ(sink->epoch_events.size(), static_cast<std::size_t>(1));
  EXPECT_EQ(sink->epoch_events[0].timestamp,
            TimePoint(std::chrono::seconds(77)));

  LambdaState ls("default_preempt_ls");
  EXPECT_EQ(ls.onPreemptUpdate(ctx, Duration::zero()),
            PreemptCleanupStatus::CleanedUp);

  // 验证 Visualizer 对空标识、数字前缀、别名碰撞、锚点冲突与自定义选项的渲染
  GraphSnapshot snap;
  snap.machine_name = "";
  snap.initial_state = "comp";
  snap.states.push_back(GraphStateInfo("", builtin::kRootStateId));
  snap.states.push_back(GraphStateInfo("123_num", builtin::kRootStateId));
  snap.states.push_back(GraphStateInfo("a-b", builtin::kRootStateId));
  snap.states.push_back(GraphStateInfo("a_b", builtin::kRootStateId));
  snap.states.push_back(
      GraphStateInfo("q\"u\\ote\nline", builtin::kRootStateId));
  snap.states.push_back(GraphStateInfo("comp", builtin::kRootStateId, true,
                                       "comp/sub", HistoryMode::Shallow));
  snap.states.push_back(GraphStateInfo("comp/sub", "comp", true,
                                       "comp/sub/leaf", HistoryMode::Deep));
  snap.states.push_back(GraphStateInfo("comp/sub/leaf", "comp/sub", false, "",
                                       HistoryMode::None, true));
  snap.states.push_back(
      GraphStateInfo("__anchor_comp", builtin::kRootStateId));
  snap.states.push_back(GraphStateInfo("__start_comp", builtin::kRootStateId));
  snap.transitions.push_back(
      GraphTransitionInfo("a-b", "ev", "a_b", TransitionKind::Local));
  snap.transitions.push_back(
      GraphTransitionInfo("q\"u\\ote\nline", "ev2", "123_num"));

  MermaidExporter::MermaidOptions m_opts;
  m_opts.highlight_active = false;
  m_opts.show_history_notes = false;
  MermaidExporter mermaid(m_opts);
  // 导出的 Mermaid 图文本
  const std::string mmd_out = mermaid.exportGraph(snap);
  EXPECT_NE(mmd_out.find("s_123_num"), std::string::npos);
  EXPECT_NE(mmd_out.find("a_b_1"), std::string::npos);
  EXPECT_NE(mmd_out.find("[local]"), std::string::npos);
  EXPECT_EQ(mmd_out.find("classDef active_state"), std::string::npos);

  DotExporter::DotOptions d_opts;
  d_opts.rankdir = "LR";
  d_opts.highlight_active = false;
  DotExporter dot(d_opts);
  // 导出的 DOT 图文本
  const std::string dot_out = dot.exportGraph(snap);
  EXPECT_NE(dot_out.find("rankdir=LR;"), std::string::npos);
  EXPECT_NE(dot_out.find("__anchor_comp_"), std::string::npos);
  EXPECT_NE(dot_out.find("__start_comp_"), std::string::npos);
  EXPECT_NE(dot_out.find("q\\\"u\\\\ote\\nline"), std::string::npos);
}

}  // 结束匿名命名空间
}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
