# `easy_sm_core` 纯 C++14 API 参考

本文档提供 `easy_sm_core` 全部 15 个公共头文件（`<easy_sm/core/*.hpp>`）的 **1:1 精确 C++14 API 规范**，涵盖类型定义、函数签名、前置/后置条件、线程安全契约、错误码与生命周期约定。

- **CMake 目标**：`easy_sm_core::easy_sm_core`（严格 `cxx_std_14`，零 ROS 依赖）
- **核心命名空间**：`easy_sm::core` 与 `easy_sm::core::builtin`
- **架构与并发原理**：参见 [系统架构设计](architecture.md)

## 从 Python 使用核心

从 [Python 实战教程](python_tutorial.md) 开始运行巡检案例，或在 [Python 接口参考](python_api.md) 中查找方法及参数。绑定层位于 `easy_sm_python/`，由独立的 CMake 入口静态链接 `easy_sm_core::easy_sm_core`，无需更改 C++ 应用的依赖或 ROS 2 的构建配置。

| Python 入口 | 对应的 C++ 操作 |
|---|---|
| `Machine(initial, transitions)`、`on()` | 解析完整状态名，再调用 `StateMachineBuilder::addState`、`addTransition` 和 `build` |
| `enter`、`update`、`exit` 装饰器 | 转发 `StateBase` 和 `CompositeState` 的生命周期回调，复制上下文供 Python 使用 |
| `post`、`send`、`tick` | `postEvent`、入队后调用 `processEvents`、`tick`。更新返回的事件通过 `postEventIfCurrent` 校验执行世代 |
| `switch`、`force` | 调用 `switchTask`，分别使用 `Graceful` 和 `ForceImmediate` 再处理事件 |
| `on(..., guard=...)` | 将条件索引绑定到 `TransitionRule::guard`，按核心的全局优先、逐级冒泡规则求值 |
| `action`、`timeout` | 在 Python 侧管理后台动作和状态驻留计时，更新时由 `postEventIfCurrent` 提交带执行世代的结果 |
| `status()`、`state` | 分别读取最近发布的活跃路径、驻留时间与候选事件，或仅调用 `currentState()` 读取叶子 |
| `observe`、`trace` | 按需接入 `IStateMachineObserver`，转发核心的接受或拒绝记录，不持有 Python 业务参数 |
| `graph` | 使用 `MermaidExporter` 或 `DotExporter` 导出原生状态图 |

Python 对象保存在 Python 侧的共享字典和参数表中，事件黑板携带参数索引。同步生命周期回调或守卫抛错时，绑定层请求核心停机，并在驱动调用返回时重新抛出原始异常。后台动作与观测器的异常处理见 [Python 接口参考](python_api.md#后台动作与超时)。上述行为仅适用于 Python 接口。

## 普通 C++ 项目接入

应用只需链接 `easy_sm_core::easy_sm_core`。这个目标会传递 `include` 目录、`cxx_std_14` 和 `Threads::Threads`，使用 MSVC 时还会传递 `/utf-8`。源码入口是 `easy_sm_core/CMakeLists.txt`，无需构建其他包。

### 在应用中编译源码

把 `easy_sm_core` 放在应用的 `third_party` 目录下。应用的 `CMakeLists.txt` 可以直接写成以下形式。

```cmake
cmake_minimum_required(VERSION 3.16)
project(my_app LANGUAGES CXX)
add_subdirectory(third_party/easy_sm_core EXCLUDE_FROM_ALL)
add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE easy_sm_core::easy_sm_core)
```

如果仓库在应用目录之外，用 `add_subdirectory("/path/to/Easy-statemachine/easy_sm_core" easy_sm_core EXCLUDE_FROM_ALL)` 指定源码和二进制目录。子目录接入时不查找 GTest，也不改动父项目的 `BUILD_TESTING`。

可直接复制[完整的 main.cpp](../easy_sm_core/examples/standalone/main.cpp)。它用 `#include <easy_sm/core/builder.hpp>` 引入装配器，以 `idle` 为初态，收到 `start` 后进入 `running`。`build()` 校验失败会返回空指针，需要定位配置错误时可先调用 `builder.validate(&error_msg)`。

### 安装后在多个项目中复用

从仓库根目录执行以下命令。`$PWD` 适用于 Bash 和 PowerShell。最后两行用仓库中的[独立示例工程](../easy_sm_core/examples/standalone/CMakeLists.txt)验证安装结果。

```sh
cmake -S easy_sm_core -B build/core -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_SHARED_LIBS=OFF
cmake --build build/core --config Release
cmake --install build/core --config Release --prefix "$PWD/install/easy_sm_core"
cmake -S easy_sm_core/examples/standalone -B build/consumer -DEASY_SM_USE_PACKAGE=ON -DCMAKE_BUILD_TYPE=Release "-DCMAKE_PREFIX_PATH=$PWD/install/easy_sm_core"
cmake --build build/consumer --config Release
```

运行 `./build/consumer/easy_sm_demo`。使用 Visual Studio 生成器时，运行 `.\build\consumer\Release\easy_sm_demo.exe`。程序应输出 `idle -> running` 并以退出码 0 结束。

在自己的应用中，将上面源码接入配置中的 `add_subdirectory(...)` 替换为 `find_package(easy_sm_core CONFIG REQUIRED)`，其余行保持不变。配置应用时传入 `-DCMAKE_PREFIX_PATH=<绝对安装前缀>`。`EASY_SM_USE_PACKAGE` 只是示例工程切换两种接入方式的选项。

若只想在本机复用已经独立构建的库，可跳过安装，配置应用时传入 `-Deasy_sm_core_DIR=<build/core 的绝对路径>`。构建目录依赖原源码路径，分发时应使用安装产物。

### 不使用 CMake 的静态链接

以下命令假设库安装在 `lib` 下。如果系统使用 `lib64` 或其他目录，请按实际安装路径替换。选用与核心库相同的工具链、架构和运行库。GCC 可从仓库根目录执行以下命令，静态库放在源文件之后。

```sh
g++ -std=c++14 -Iinstall/easy_sm_core/include easy_sm_core/examples/standalone/main.cpp install/easy_sm_core/lib/libeasy_sm_core.a -pthread -o build/manual_demo
```

使用默认 Release 运行库的 MSVC 用户，可在对应架构的开发者命令行中执行以下命令。

```bat
cl /nologo /std:c++14 /EHsc /utf-8 /MD /Iinstall/easy_sm_core/include easy_sm_core/examples/standalone/main.cpp install/easy_sm_core/lib/easy_sm_core.lib /Fobuild/manual_demo.obj /Febuild/manual_demo.exe
```

### 常见问题

| 现象 | 检查方法 |
|---|---|
| CMake 找不到 `easy_sm_coreConfig.cmake` | 检查是否执行了 `cmake --install`，`CMAKE_PREFIX_PATH` 应指向包含 `include`、`lib` 的安装前缀。也可将 `easy_sm_core_DIR` 直接指向含有配置文件的目录 |
| 能包含头文件，链接时报 `undefined reference` 或 `LNK2019` | 核心库含有编译单元。确认应用目标链接了 `easy_sm_core::easy_sm_core`，并检查编译器、位数、Debug/Release 和 C++ 运行库是否一致 |
| MSVC 报字符集选项冲突 | 检查应用目标是否同时指定了 `/utf-8` 与不同的 `/source-charset` 或 `/execution-charset`。公开头文件按 UTF-8 保存 |
| Windows 启动时找不到 DLL | 使用 `-DBUILD_SHARED_LIBS=ON` 构建动态库时，将安装目录下 `bin` 中的 DLL 复制到可执行文件旁，或将该目录加入运行时 `PATH`。示例工程会自动复制核心 DLL |
| 配置时提示缺少 GTest | 单独构建库时可显式传 `-DBUILD_TESTING=OFF`。未指定时根据本机能否找到 GTest 决定默认值，显式开启测试需要安装 GTest |
| 事件入队成功，状态没有变化 | `postEvent()` 不启动工作线程。纯事件模式用 `processEvents()` 消费队列。需要 `onUpdate`、超时检测或推进异步抢占时定期调用 `tick()`。不要在唯一的驱动线程上一入队就阻塞等待 `switchTaskAsync()` 的结果 |

---

## 头文件索引

1. [easy_sm/core/types.hpp](#easysmcoretypeshpp)
2. [easy_sm/core/clock.hpp](#easysmcoreclockhpp)
3. [easy_sm/core/logger.hpp](#easysmcoreloggerhpp)
4. [easy_sm/core/cancel_token.hpp](#easysmcorecanceltokenhpp)
5. [easy_sm/core/blackboard.hpp](#easysmcoreblackboardhpp)
6. [easy_sm/core/event.hpp](#easysmcoreeventhpp)
7. [easy_sm/core/state_context.hpp](#easysmcorestatecontexthpp)
8. [easy_sm/core/state.hpp](#easysmcorestatehpp)
9. [easy_sm/core/lambda_state.hpp](#easysmcorelambdastatehpp)
10. [easy_sm/core/transition.hpp](#easysmcoretransitionhpp)
11. [easy_sm/core/hooks.hpp](#easysmcorehookshpp)
12. [easy_sm/core/task_registry.hpp](#easysmcoretaskregistryhpp)
13. [easy_sm/core/visualizer.hpp](#easysmcorevisualizerhpp)
14. [easy_sm/core/state_machine.hpp](#easysmcorestatemachinehpp)
15. [easy_sm/core/builder.hpp](#easysmcorebuilderhpp)

---

## `easy_sm/core/types.hpp`

定义状态机核心类型别名、强类型枚举、内置保留常量与错误码字符串转换函数。

### 类型别名

```cpp
namespace easy_sm {
namespace core {

using StateId = std::string;
using EventId = std::string;
using ExecutionEpoch = std::uint64_t;
using TimePoint = std::chrono::steady_clock::time_point;
using Duration = std::chrono::steady_clock::duration;

}  // namespace core
}  // namespace easy_sm
```

### 枚举类型

| 枚举名 | 底层类型 | 枚举值 | 语义说明 |
|---|---|---|---|
| `ErrorCode` | `std::int32_t` | `Ok = 0`, `NotStarted`, `AlreadyStarted`, `StateNotFound`, `DuplicateState`, `InvalidHierarchy`, `TransitionRejected`, `PreemptRejected`, `QueueFull`, `TypeMismatch`, `KeyNotFound`, `InvalidArgument`, `Timeout`, `InternalError` | 核心库统一返回码；与 `easy_sm_msgs` 中 `int32 error_code` 数值一一对应 |
| `EventPriority` | `std::uint8_t` | `Low = 0`, `Normal = 1`, `High = 2`, `Critical = 3` | 事件排队优先级；`Critical` 满队时可挤出低优先级普通事件 |
| `UpdateResult` | `std::uint8_t` | `Idle = 0`, `Running`, `Succeeded`, `Failed` | `IState::onUpdate` 返回值；`Succeeded`/`Failed` 自动入队内置结果事件 |
| `PreemptPolicy` | `std::uint8_t` | `RejectIfBusy = 0`, `Graceful`, `ForceImmediate` | 任务切换抢占策略 |
| `PreemptAck` | `std::uint8_t` | `Immediate = 0`, `AsyncCleanup` | `IState::onPreemptRequested` 响应：立即退出或进入异步清理阶段 |
| `PreemptCleanupStatus` | `std::uint8_t` | `InProgress = 0`, `CleanedUp`, `Failed` | `IState::onPreemptUpdate` 清理推进状态 |
| `HistoryMode` | `std::uint8_t` | `None = 0`, `Shallow`, `Deep` | 复合状态历史恢复策略 |
| `TransitionKind` | `std::uint8_t` | `External = 0`, `Internal`, `Local` | 状态转移语义（外部退出重入 / 内部动作 / 局部保活父状态） |

### 内置常量与辅助函数

```cpp
namespace easy_sm {
namespace core {
namespace builtin {

constexpr const char* kRootStateId = "root";
constexpr const char* kEventStateSucceeded = "__sm.state.succeeded";
constexpr const char* kEventStateFailed = "__sm.state.failed";
constexpr const char* kEventStateTimeout = "__sm.state.timeout";
constexpr const char* kEventSwitchTask = "__sm.cmd.switch_task";

}  // namespace builtin

inline const char* errorCodeToString(ErrorCode code) noexcept;

}  // namespace core
}  // namespace easy_sm
```

- **契约**：`StateMachineBuilder` 禁止将 `"root"` 或 `"*"` 注册为状态 ID（返回 `ErrorCode::InvalidArgument`）。`errorCodeToString` 对未识别枚举值返回 `"Unknown"`且永不抛异常。

---

## `easy_sm/core/clock.hpp`

提供单调时钟抽象，支持真实时间与确定性单元测试时钟注入。

```cpp
class IClock {
 public:
  virtual ~IClock() = default;
  virtual TimePoint now() const = 0;
};

class SteadyClock : public IClock {
 public:
  TimePoint now() const override;
};

class MockClock : public IClock {
 public:
  explicit MockClock(TimePoint initial_time = TimePoint());
  TimePoint now() const override;
  void advance(Duration dt);
  void setNow(TimePoint time);
};
```

- **线程安全**：`SteadyClock` 与 `MockClock` 均为线程安全（`MockClock` 内部使用 `std::mutex` 保护时间点读写）。

---

## `easy_sm/core/logger.hpp`

提供分层日志接口、静默空日志器与线程安全的控制台日志器。

```cpp
enum class LogLevel : std::uint8_t { Debug = 0, Info = 1, Warn = 2, Error = 3, Off = 4 };

class ILogger {
 public:
  virtual ~ILogger() = default;
  virtual void debug(const std::string& msg) = 0;
  virtual void info(const std::string& msg) = 0;
  virtual void warn(const std::string& msg) = 0;
  virtual void error(const std::string& msg) = 0;
};

class NullLogger : public ILogger {
 public:
  void debug(const std::string& msg) override;
  void info(const std::string& msg) override;
  void warn(const std::string& msg) override;
  void error(const std::string& msg) override;
};

class ConsoleLogger : public ILogger {
 public:
  explicit ConsoleLogger(LogLevel min_level = LogLevel::Debug);
  void setLevel(LogLevel level);
  LogLevel level() const;
  void debug(const std::string& msg) override;
  void info(const std::string& msg) override;
  void warn(const std::string& msg) override;
  void error(const std::string& msg) override;
};
```

- **行为与线程安全**：`ConsoleLogger` 通过内部 `std::mutex` 保护过滤与输出；`[DEBUG]`/`[INFO]` 写入 `std::cout`，`[WARN]`/`[ERROR]` 写入 `std::cerr`。

---

## `easy_sm/core/cancel_token.hpp`

基于共享状态（`std::shared_ptr<SharedState>`）实现跨线程、跨异步回调的协作式取消信号。

```cpp
class CancelToken {
 public:
  using CancelCallback = std::function<void()>;

  CancelToken() = default;
  bool isCancelled() const noexcept;
  ExecutionEpoch epoch() const noexcept;
  void onCancel(CancelCallback cb) const;
};

class CancelSource {
 public:
  explicit CancelSource(ExecutionEpoch epoch);
  CancelSource(const CancelSource&) = delete;
  CancelSource& operator=(const CancelSource&) = delete;
  CancelSource(CancelSource&&) noexcept = default;
  CancelSource& operator=(CancelSource&&) noexcept = default;

  CancelToken token() const;
  void cancel();
  bool isCancelled() const noexcept;
};
```

- **契约与防死锁保证**：
  - 默认构造的 `CancelToken`：`isCancelled() == false`，`epoch() == 0`，`onCancel` 为空操作。
  - `CancelSource::cancel()` 幂等（基于 `std::atomic<bool>::exchange`）；回调列表在释放内部互斥锁后依次执行，并隔离所有异常。
  - 若在 `cancel()` 之后调用 `CancelToken::onCancel(cb)`，`cb` 会立即在当前线程、锁外同步执行一次（因此回调内部可安全再次查询 `isCancelled()` 或注册新回调而不会死锁）。

---

## `easy_sm/core/blackboard.hpp`

基于 C++14 类型擦除基类 `HolderBase` 与 `std::type_index` 实现的类型安全作用域黑板。

```cpp
class Blackboard : public std::enable_shared_from_this<Blackboard> {
 public:
  using SubscriptionId = std::uint64_t;
  using ChangeCallback = std::function<void(const std::string& key)>;
  using ValueToStringFn = std::function<std::string(const void* value_ptr)>;

  static std::shared_ptr<Blackboard> createRoot();
  std::shared_ptr<Blackboard> createChildScope();

  template <typename T>
  void set(const std::string& key, T value);

  template <typename T>
  void setGlobal(const std::string& key, T value);

  template <typename T>
  bool tryGet(const std::string& key, T& out_value) const;

  template <typename T>
  typename std::decay<const T>::type getOr(const std::string& key,
                                           const T& default_value) const;

  template <typename T>
  typename std::decay<T>::type get(const std::string& key) const;

  bool has(const std::string& key) const;

  template <typename T>
  bool hasType(const std::string& key) const;

  bool erase(const std::string& key);
  void clearLocal();
  std::vector<std::string> keys(bool include_parent = true) const;

  SubscriptionId subscribe(const std::string& key, ChangeCallback cb);
  void unsubscribe(SubscriptionId id);

  template <typename T>
  static void registerSerializer(std::function<std::string(const T&)> fn);

  std::unordered_map<std::string, std::string> dumpSummary(
      bool include_parent = true) const;
};
```

- **作用域与遮蔽语义**：
  - `set` / `setGlobal` 自动对 `T` 执行 `std::decay<T>::type`（例如字符串字面量存为 `const char*`，`const int&` 存为 `int`）。显式传入左值引用时保存副本，调用方的 `shared_ptr` 仍保留所有权。
  - `tryGet` / `getOr` / `get` / `has` / `hasType` 沿子 -> 父作用域链向上查找。一旦某键在子作用域存在（即使类型不同），即发生**遮蔽**，`hasType<OtherT>` 与 `tryGet<OtherT>` 返回 `false`（不会越过子作用域读取父作用域同名键）。
  - `get<T>` 在键不存在或类型不匹配时抛出 `std::runtime_error`；`tryGet` 与 `getOr` 永不因类型或缺失抛异常。
- **订阅与线程安全**：
  - 每个 `Blackboard` 节点使用独立 `std::mutex`；`setGlobal` 沿父链定位根节点后调用根节点的 `set`（因此仅触发写入目标节点上注册的 `watchers_`）。
  - `ChangeCallback` 在释放节点锁后执行并捕获异常，回调内部可安全重入 `get`/`set`/`unsubscribe`。
  - 覆盖、删除、清空局部值和注销订阅时，旧值或回调捕获的资源在黑板解锁后释放。
  - `dumpSummary()` 内置对 `int`、`int64_t`、`double`、`bool`、`std::string`、`const char*` 等常见类型格式化，自定义类型可通过 `registerSerializer<T>` 注册全局调试转换器。

---

## `easy_sm/core/event.hpp`

定义状态机调度事件数据结构。

```cpp
struct Event {
  EventId id;
  EventPriority priority{EventPriority::Normal};
  std::string source;
  std::shared_ptr<Blackboard> payload;
  TimePoint timestamp{};

  Event() = default;

  explicit Event(EventId event_id,
                 EventPriority prio = EventPriority::Normal,
                 std::string src = "",
                 std::shared_ptr<Blackboard> data = nullptr,
                 TimePoint ts = TimePoint());

  static Event make(const EventId& id,
                    EventPriority prio = EventPriority::Normal,
                    const std::string& source = "",
                    std::shared_ptr<Blackboard> payload = nullptr);
};
```

- **注意**：构造函数为 `explicit`，防止 `std::string` 隐式构造 `Event` 导致 `postEvent` 重载二义性。

---

## `easy_sm/core/state_context.hpp`

定义状态执行上下文与事件接收端解耦接口。`StateContext` 支持安全按值拷贝到异步线程与 ROS 回调中。

```cpp
class IStateContextSink {
 public:
  virtual ~IStateContextSink() = default;
  virtual ErrorCode postEvent(const Event& event) = 0;
  virtual bool postEventIfCurrent(ExecutionEpoch epoch, const Event& event) = 0;
};

struct StateContextInit {
  StateContextInit() = default;
  std::weak_ptr<IStateContextSink> sink;
  std::shared_ptr<Blackboard> root_blackboard;
  std::shared_ptr<Blackboard> local_blackboard;
  CancelToken cancel_token;
  ExecutionEpoch epoch{0};
  StateId state_id;
  std::vector<StateId> active_state_path;
  std::shared_ptr<const Event> trigger_event;
  TimePoint enter_time{};
  std::shared_ptr<IClock> clock;
  std::shared_ptr<ILogger> logger;
};

class StateContext {
 public:
  StateContext();
  explicit StateContext(StateContextInit init);

  ErrorCode postEvent(const Event& event);
  ErrorCode postEvent(const EventId& event_id,
                      EventPriority prio = EventPriority::Normal);

  bool postEventIfCurrent(ExecutionEpoch epoch, const Event& event);
  bool postEventIfCurrent(ExecutionEpoch epoch,
                          const EventId& event_id,
                          EventPriority prio = EventPriority::Normal);

  Blackboard& blackboard();
  const Blackboard& blackboard() const;
  Blackboard& localBlackboard();
  const Blackboard& localBlackboard() const;

  CancelToken cancelToken() const;
  ExecutionEpoch epoch() const noexcept;
  const StateId& stateId() const noexcept;
  const std::vector<StateId>& activeStatePath() const noexcept;
  const Event* triggerEvent() const noexcept;
  TimePoint now() const;
  Duration timeInState() const;
  ILogger& logger() const;
};
```

- **契约与边界行为**：
  - 若 `StateMachine` 已停止或析构导致 `sink` 过期，`postEvent` 返回 `ErrorCode::NotStarted`，`postEventIfCurrent` 返回 `false`。
  - `postEventIfCurrent(0, ...)` 恒返回 `false`；以标识字符串重载调用 `postEvent` / `postEventIfCurrent` 时自动设置 `source = "state:" + stateId()`（若 `stateId()` 为空，如默认构造的 `StateContext`，则为 `"state"`）并补全当前时钟时间戳。
  - `StateContext` 默认构造时自动创建兜底根黑板、`SteadyClock` 与 `NullLogger`，保证单测与独立调用无空指针解引用。

---

## `easy_sm/core/state.hpp`

定义状态抽象接口 `IState`、推荐继承基类 `StateBase` 与复合状态基类 `CompositeState`。

```cpp
class IState {
 public:
  virtual ~IState() = default;
  virtual const StateId& id() const noexcept = 0;
  virtual bool isComposite() const noexcept = 0;
  virtual bool isPreemptable(const StateContext& ctx) const = 0;
  virtual void onEnter(StateContext& ctx) = 0;
  virtual UpdateResult onUpdate(StateContext& ctx, Duration dt) = 0;
  virtual void onExit(StateContext& ctx) = 0;
  virtual PreemptAck onPreemptRequested(StateContext& ctx,
                                        const std::string& reason) = 0;
  virtual PreemptCleanupStatus onPreemptUpdate(StateContext& ctx,
                                               Duration dt) = 0;
};

class StateBase : public IState {
 public:
  explicit StateBase(StateId id);
  ~StateBase() override = default;

  const StateId& id() const noexcept override;
  bool isComposite() const noexcept override;         // 默认 false
  bool isPreemptable(const StateContext&) const override;  // 默认 true
  void onEnter(StateContext&) override;
  UpdateResult onUpdate(StateContext&, Duration) override; // 默认 UpdateResult::Idle
  void onExit(StateContext&) override;
  PreemptAck onPreemptRequested(StateContext&, const std::string&) override; // 默认 PreemptAck::Immediate
  PreemptCleanupStatus onPreemptUpdate(StateContext&, Duration) override;    // 默认 PreemptCleanupStatus::CleanedUp
};

class CompositeState : public StateBase {
 public:
  CompositeState(StateId id,
                 StateId initial_child,
                 HistoryMode history_mode = HistoryMode::None);
  ~CompositeState() override = default;

  bool isComposite() const noexcept override;         // 返回 true
  const StateId& initialChild() const noexcept;
  HistoryMode historyMode() const noexcept;
};
```

---

## `easy_sm/core/lambda_state.hpp`

支持流式 Lambda 回调装配的轻量级状态实现（同时提供别名 `LambdaStateBuilder`）。

```cpp
class LambdaState : public StateBase {
 public:
  using EnterFn = std::function<void(StateContext&)>;
  using UpdateFn = std::function<UpdateResult(StateContext&, Duration)>;
  using ExitFn = std::function<void(StateContext&)>;
  using PreemptCheckFn = std::function<bool(const StateContext&)>;
  using PreemptReqFn = std::function<PreemptAck(StateContext&, const std::string&)>;
  using PreemptUpdateFn = std::function<PreemptCleanupStatus(StateContext&, Duration)>;

  explicit LambdaState(StateId id);

  LambdaState& onEnter(EnterFn fn);
  LambdaState& onUpdate(UpdateFn fn);
  LambdaState& onExit(ExitFn fn);
  LambdaState& preemptable(PreemptCheckFn fn);

  template <typename BoolT>
  typename std::enable_if<
      std::is_same<typename std::decay<BoolT>::type, bool>::value,
      LambdaState&>::type
  preemptable(BoolT allow);

  LambdaState& onPreemptRequested(PreemptReqFn fn);
  LambdaState& onPreemptUpdate(PreemptUpdateFn fn);

  // IState 覆写：已绑定回调时转发执行，否则委托给 StateBase 默认实现
  bool isPreemptable(const StateContext& ctx) const override;
  void onEnter(StateContext& ctx) override;
  UpdateResult onUpdate(StateContext& ctx, Duration dt) override;
  void onExit(StateContext& ctx) override;
  PreemptAck onPreemptRequested(StateContext& ctx,
                                const std::string& reason) override;
  PreemptCleanupStatus onPreemptUpdate(StateContext& ctx,
                                       Duration dt) override;
};

using LambdaStateBuilder = LambdaState;
```

- **说明**：`preemptable(BoolT)` 使用 SFINAE 精确限定 `bool` 类型，避免函数指针或 Lambda 隐式转为 `bool` 造成重载二义性。

---

## `easy_sm/core/transition.hpp`

定义转移守卫、转移动作、转移规则结构体及单状态运行时配置。

```cpp
using GuardFn = std::function<bool(const StateContext&, const Event&)>;
using TransitionActionFn = std::function<void(StateContext&, const Event&)>;

struct TransitionRule {
  StateId from;
  EventId event;
  StateId to;
  TransitionKind kind{TransitionKind::External};
  GuardFn guard;
  TransitionActionFn action;
  int priority{0};
  std::string description;

  TransitionRule() = default;
  TransitionRule(StateId from_state,
                 EventId event_id,
                 StateId to_state,
                 TransitionKind transition_kind = TransitionKind::External,
                 GuardFn guard_fn = nullptr,
                 TransitionActionFn action_fn = nullptr,
                 int rule_priority = 0,
                 std::string desc = "");
};

struct StateConfig {
  Duration timeout{Duration::zero()};
  Duration preempt_timeout{std::chrono::seconds(5)};
  bool isolate_local_blackboard{true};

  StateConfig() = default;
  StateConfig(Duration timeout_val,
              Duration preempt_timeout_val = std::chrono::seconds(5),
              bool isolate_bb = true);
};
```

- **契约**：`timeout > Duration::zero()` 时启用驻留超时（在 `tick()` 中按单调时钟触发 `builtin::kEventStateTimeout`）；负 `timeout` 或负 `preempt_timeout` 将被 `StateMachineBuilder::validate()` 拒绝（`ErrorCode::InvalidArgument`）。

---

## `easy_sm/core/hooks.hpp`

定义只读观测钩子接口 `IStateMachineObserver` 与转移前置拦截器接口 `ITransitionInterceptor`。

```cpp
struct TransitionRecord {
  StateId from_leaf;
  StateId to_leaf;
  EventId event_id;
  std::string reason;
  TimePoint timestamp{};
  bool accepted{true};

  TransitionRecord() = default;
  TransitionRecord(StateId from_state,
                   StateId to_state,
                   EventId ev_id,
                   std::string detail_reason = "",
                   TimePoint ts = TimePoint(),
                   bool is_accepted = true);
};

class IStateMachineObserver {
 public:
  virtual ~IStateMachineObserver() = default;
  virtual void onStateEnter(const StateId&, TimePoint) {}
  virtual void onStateExit(const StateId&, TimePoint) {}
  virtual void onTransition(const TransitionRecord&) {}
  virtual void onTransitionRejected(const TransitionRecord&) {}
  virtual void onPreemptStart(const StateId&, const StateId&, const std::string&) {}
  virtual void onTimeout(const StateId&, Duration) {}
  virtual void onError(ErrorCode, const std::string&) {}
};

struct InterceptDecision {
  bool allow{true};
  std::string reject_reason;

  InterceptDecision() = default;
  InterceptDecision(bool allow_val, std::string reason_val = "");
};

class ITransitionInterceptor {
 public:
  virtual ~ITransitionInterceptor() = default;
  virtual InterceptDecision beforeTransition(const TransitionRule& rule,
                                             const StateContext& ctx,
                                             const Event& event) = 0;
};
```

- **线程安全提醒**：
  - `onStateEnter`、`onStateExit`、`onTransition`、`onTransitionRejected`、`onPreemptStart`、`onTimeout` 均在 `driver_mutex_` 串行化步进上下文中触发；抛出的异常会被捕获并忽略。
  - `onError` **可能由外部线程在调用 `postEvent`、`postEventIfCurrent`、`switchTask` 或 `switchTaskAsync` 时并发触发**（例如队列满或目标状态不存在），观测器实现类必须保证 `onError` 自身线程安全。
  - `ITransitionInterceptor::beforeTransition` 若抛出异常，引擎记录 `onError(ErrorCode::InternalError, ...)` 并视作拒绝转移。

---

## `easy_sm/core/task_registry.hpp`

提供任务类型注册表、抽象工厂及配置加载器接口，支持声明式装配状态机。

```cpp
class IStateFactory {
 public:
  virtual ~IStateFactory() = default;
  virtual std::shared_ptr<IState> create(const StateId& id,
                                         const Blackboard& init_params) = 0;
};

class TaskRegistry {
 public:
  void registerFactory(const std::string& type_name,
                       std::shared_ptr<IStateFactory> factory);

  template <typename StateT>
  void registerStateType(const std::string& type_name);

  std::shared_ptr<IState> instantiate(const std::string& type_name,
                                      const StateId& id,
                                      const Blackboard& init_params) const;

  bool hasType(const std::string& type_name) const;
  bool unregisterFactory(const std::string& type_name);
  std::vector<std::string> registeredTypes() const;
};

class IConfigLoader {
 public:
  virtual ~IConfigLoader() = default;
  virtual ErrorCode loadInto(const std::string& source_path,
                             const TaskRegistry& registry,
                             StateMachineBuilder& builder) const = 0;
};
```

- **SFINAE 构造优先级**：`registerStateType<StateT>` 在编译期按以下优先级自动探测可用构造函数：
  1. `StateT(const StateId&, const Blackboard&)`
  2. `StateT(const StateId&)`
  3. `StateT()`
- **线程安全与边界**：`TaskRegistry` 所有读写方法均受内部 `std::mutex` 保护；空 `type_name` 或空 `factory` 在 `registerFactory` 中静默忽略，未注册类型在 `instantiate` 中返回 `nullptr`。

---

## `easy_sm/core/visualizer.hpp`

定义图快照模型与可视化导出器（Mermaid `stateDiagram-v2` 与 Graphviz `DOT`）。

```cpp
struct GraphStateInfo {
  StateId id;
  StateId parent{builtin::kRootStateId};
  bool is_composite{false};
  StateId initial_child;
  HistoryMode history_mode{HistoryMode::None};
  bool is_active{false};

  GraphStateInfo() = default;
  GraphStateInfo(StateId state_id,
                 StateId parent_id = builtin::kRootStateId,
                 bool composite = false,
                 StateId init_child = "",
                 HistoryMode hist_mode = HistoryMode::None,
                 bool active = false);
};

struct GraphTransitionInfo {
  StateId from;
  EventId event;
  StateId to;
  TransitionKind kind{TransitionKind::External};
  std::string description;

  GraphTransitionInfo() = default;
  GraphTransitionInfo(StateId from_state,
                      EventId event_id,
                      StateId to_state,
                      TransitionKind transition_kind = TransitionKind::External,
                      std::string desc = "");
};

struct GraphSnapshot {
  std::string machine_name{"easy_sm"};
  StateId initial_state;
  std::vector<GraphStateInfo> states;
  std::vector<GraphTransitionInfo> transitions;
  std::vector<StateId> active_path;

  GraphSnapshot() = default;
};

class IGraphExporter {
 public:
  virtual ~IGraphExporter() = default;
  virtual std::string exportGraph(const GraphSnapshot& snapshot) const = 0;
};

class MermaidExporter : public IGraphExporter {
 public:
  struct MermaidOptions {
    bool show_history_notes{true};
    bool highlight_active{true};
    MermaidOptions() = default;
  };

  MermaidExporter();
  explicit MermaidExporter(MermaidOptions options);
  std::string exportGraph(const GraphSnapshot& snapshot) const override;
};

class DotExporter : public IGraphExporter {
 public:
  struct DotOptions {
    std::string rankdir{"TB"};
    bool highlight_active{true};
    DotOptions() = default;
  };

  DotExporter();
  explicit DotExporter(DotOptions options);
  std::string exportGraph(const GraphSnapshot& snapshot) const override;
};
```

- **渲染细节**：自动清洗含 `/` 或数字开头的标识符并去重别名，保留原始状态 ID 作为显示标签；`MermaidExporter` 标注 `[H]` / `[H*]` 与 `classDef active_state`；`DotExporter` 启用 `compound=true`、为复合状态生成子图簇与隐形边界锚点并处理 `lhead` / `ltail` 防止 Graphviz 越界告警。

---

## `easy_sm/core/state_machine.hpp`

核心运行时引擎类（不可拷贝、可移动）及配置选项结构体。

```cpp
struct StateMachineOptions {
  std::string name{"easy_sm"};
  std::size_t max_event_queue_size{256};
  bool allow_direct_task_switch{true};
  std::shared_ptr<IClock> clock;
  std::shared_ptr<ILogger> logger;
  std::shared_ptr<Blackboard> blackboard;
  std::function<void()> wakeup_callback;

  StateMachineOptions() = default;
  explicit StateMachineOptions(std::string machine_name,
                               std::size_t queue_size = 256,
                               bool allow_switch = true,
                               std::shared_ptr<IClock> clk = nullptr,
                               std::shared_ptr<ILogger> log = nullptr,
                               std::shared_ptr<Blackboard> bb = nullptr,
                               std::function<void()> wakeup_cb = nullptr);
};

class StateMachine {
 public:
  using WakeupCallback = std::function<void()>;

  StateMachine(const StateMachine&) = delete;
  StateMachine& operator=(const StateMachine&) = delete;
  StateMachine(StateMachine&&) noexcept;
  StateMachine& operator=(StateMachine&&) noexcept;
  ~StateMachine();

  // 生命周期控制
  ErrorCode start();
  ErrorCode stop();
  ErrorCode reset();
  bool isRunning() const noexcept;
  bool isPreempting() const noexcept;

  // 线程安全事件投递与任务切换
  ErrorCode postEvent(const Event& event);
  ErrorCode postEvent(const EventId& event_id,
                      EventPriority prio = EventPriority::Normal);
  bool postEventIfCurrent(ExecutionEpoch epoch, const Event& event);
  bool postEventIfCurrent(ExecutionEpoch epoch,
                          const EventId& event_id,
                          EventPriority prio = EventPriority::Normal);

  ErrorCode switchTask(const StateId& target_state,
                       PreemptPolicy policy = PreemptPolicy::Graceful,
                       std::shared_ptr<Blackboard> task_params = nullptr,
                       const std::string& reason = "");

  std::future<ErrorCode> switchTaskAsync(
      const StateId& target_state,
      PreemptPolicy policy = PreemptPolicy::Graceful,
      std::shared_ptr<Blackboard> task_params = nullptr,
      const std::string& reason = "");

  // 驱动推进与唤醒回调
  ErrorCode tick();
  std::size_t processEvents(std::size_t max_events = 64);
  void setWakeupCallback(WakeupCallback cb);

  // 观测与拦截钩子管理
  void addObserver(std::shared_ptr<IStateMachineObserver> observer);
  void removeObserver(const std::shared_ptr<IStateMachineObserver>& observer);
  void addInterceptor(std::shared_ptr<ITransitionInterceptor> interceptor);
  void removeInterceptor(
      const std::shared_ptr<ITransitionInterceptor>& interceptor);

  // 线程安全快照查询与导出
  const std::string& name() const noexcept;
  StateId currentState() const;
  StateId currentLeafState() const;
  std::vector<StateId> activeStatePath() const;
  Duration timeInState() const;
  std::shared_ptr<Blackboard> blackboard() const;
  std::vector<EventId> availableEvents() const;
  std::vector<StateId> registeredStates() const;
  std::string exportGraph(const IGraphExporter& exporter) const;
};
```

### 关键方法契约

- **`start()`**：未运行时返回 `ErrorCode::Ok`，已运行返回 `ErrorCode::AlreadyStarted`，在步进回调内重入调用返回 `ErrorCode::InternalError`。
- **`stop()` / `reset()`** 在步进回调内调用时延迟到最外层步进退出后执行，挂起的 `switchTaskAsync` 回执结算为 `ErrorCode::NotStarted`。`stop()` 会记录当前复合状态的历史，再次进入时按 `HistoryMode` 恢复。未运行时 `stop()` 返回 `ErrorCode::NotStarted`。`reset()` 清空历史与计时，重复调用返回 `Ok`。
- **内置事件** 先匹配全局规则。引擎生成的超时、成功或失败事件从产生事件的状态开始向父状态冒泡，子状态不会误处理父状态的结果。用户投递的事件仍从当前叶子开始冒泡。
- **`switchTask` / `switchTaskAsync`**：
  - 未运行返回 `NotStarted`；`allow_direct_task_switch == false` 返回 `TransitionRejected`；空目标、`root` 或未注册状态返回 `StateNotFound`；`RejectIfBusy` 且正在抢占时提前返回 `PreemptRejected`；队列满返回 `QueueFull`（`ForceImmediate` 按 `Critical` 优先级挤出低优先级事件）。
  - `ForceImmediate` 或紧急事件覆盖异步抢占时，已取消的公共祖先也会退出并按目标路径重新进入，旧世代失效。被覆盖的切换回执返回 `PreemptRejected`。
  - **回执永不悬空**：`switchTaskAsync` 返回的 `std::future<ErrorCode>` 保证在切换成功（`Ok`）、被停止/重置/析构（`NotStarted`）、被队列挤出（`QueueFull`）或被更高优抢占/拦截拒绝（`PreemptRejected` / `TransitionRejected`）时完成结算，绝不抛出 `std::future_error(broken_promise)`。
- **查询接口**：`currentState()`（与 `currentLeafState()` 等价）、`activeStatePath()`、`timeInState()`、`availableEvents()`、`registeredStates()` 与 `exportGraph()` 均可在外部任意线程并发读取且不阻塞于 `driver_mutex_`。未运行或停止后 `currentState()` 返回空字符串，`activeStatePath()` 与 `availableEvents()` 返回空列表，`timeInState()` 返回 `Duration::zero()`；`registeredStates()` 返回所有已注册非根状态（按注册顺序）。

---

## `easy_sm/core/builder.hpp`

提供流式拓扑定义、全量一致性校验与引擎实例建造能力。

```cpp
class StateMachineBuilder {
 public:
  explicit StateMachineBuilder(StateMachineOptions opts = StateMachineOptions());

  StateMachineBuilder& addState(
      std::shared_ptr<IState> state,
      const StateId& parent = builtin::kRootStateId,
      const StateConfig& cfg = StateConfig());

  StateMachineBuilder& addLambdaState(
      const StateId& id,
      std::function<void(LambdaState&)> configure,
      const StateId& parent = builtin::kRootStateId,
      const StateConfig& cfg = StateConfig());

  StateMachineBuilder& addCompositeState(
      const StateId& id,
      const StateId& initial_child,
      HistoryMode history = HistoryMode::None,
      const StateId& parent = builtin::kRootStateId,
      const StateConfig& cfg = StateConfig());

  StateMachineBuilder& setInitialState(const StateId& state_id);

  StateMachineBuilder& addTransition(const TransitionRule& rule);
  StateMachineBuilder& addTransition(const StateId& from,
                                     const EventId& event,
                                     const StateId& to,
                                     GuardFn guard = nullptr,
                                     TransitionActionFn action = nullptr);

  StateMachineBuilder& onDone(const StateId& from,
                              const StateId& to,
                              GuardFn guard = nullptr,
                              TransitionActionFn action = nullptr);
  StateMachineBuilder& onFail(const StateId& from,
                              const StateId& to,
                              GuardFn guard = nullptr,
                              TransitionActionFn action = nullptr);
  StateMachineBuilder& onTimeout(const StateId& from,
                                 const StateId& to,
                                 GuardFn guard = nullptr,
                                 TransitionActionFn action = nullptr);

  StateMachineBuilder& addGlobalTransition(const EventId& event,
                                           const StateId& to,
                                           GuardFn guard = nullptr,
                                           TransitionActionFn action = nullptr,
                                           int priority = 0);

  StateMachineBuilder& addObserver(std::shared_ptr<IStateMachineObserver> observer);
  StateMachineBuilder& addInterceptor(
      std::shared_ptr<ITransitionInterceptor> interceptor);

  ErrorCode validate(std::string* error_msg = nullptr) const;
  std::unique_ptr<StateMachine> build();
};
```

### `validate()` 校验矩阵

| 校验项 | 失败条件 | 返回错误码 |
|---|---|---|
| 队列容量 | `options.max_event_queue_size == 0` | `ErrorCode::InvalidArgument` |
| 状态非空 | 未注册任何状态 | `ErrorCode::StateNotFound` |
| 状态对象/标识 | 空 `IState` 指针、空 ID、`id == "root"`、`id == "*"` | `ErrorCode::InvalidArgument` |
| 状态时长配置 | `StateConfig::timeout < 0` 或 `preempt_timeout < 0` | `ErrorCode::InvalidArgument` |
| 重复状态 | 同一 `StateId` 重复注册 | `ErrorCode::DuplicateState` |
| 层次合法性 | `parent == "*"`、父状态未注册、父状态非 `CompositeState`、三色 DFS 检测到层次环路、`CompositeState::initialChild()` 缺失/未注册/归属非当前复合状态 | `ErrorCode::InvalidHierarchy` |
| 顶层初始状态 | 未调用 `setInitialState`、为 `"root"`/`"*"` 或未注册 | `ErrorCode::StateNotFound` / `ErrorCode::InvalidArgument` |
| 转移规则 | 空 `event`、`from` 为空/`"root"` 或未注册（`*` 例外）、`Internal` 转移指定了不同于 `from` 的非空 `to`、非 `Internal` 转移 `to` 为空/`"root"`/`"*"` 或未注册 | `ErrorCode::InvalidArgument` / `ErrorCode::StateNotFound` |

校验通过时 `validate()` 清空 `*error_msg` 并返回 `ErrorCode::Ok`；校验失败时 `build()` 返回 `nullptr`。
