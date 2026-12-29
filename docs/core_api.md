# C++ 核心 API 参考

[文档首页](index.md) · [核心概念](concepts.md) · [C++ 教程](cpp_tutorial.md) · [头文件索引](#头文件索引) · [错误码速查](#错误码速查) · [常见问题](#常见问题)

`easy_sm_core` 提供 C++14 分层状态机，应用只需链接 `easy_sm_core::easy_sm_core`。公共接口位于 `easy_sm::core` 命名空间，保留事件和根状态常量位于 `easy_sm::core::builtin`。下文省略私有成员与函数实现，完整声明可从对应头文件查看。

## 按任务查找

| 我要做什么 | 先看这里 | 常用接口 |
|---|---|---|
| 让第一个程序跑起来 | [接入 CMake](#普通-c-项目接入) · [完整程序](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/examples/standalone/main.cpp) | `#include <easy_sm/core/builder.hpp>` |
| 声明状态、构造状态机 | [构建与校验](#构建与校验) · [状态类型](#state) | `addLambdaState`、`addCompositeState`、`validate`、`build` |
| 根据条件选择分支 | [守卫与动作](#守卫与动作) · [拦截器](#hooks) | `addTransition`、`GuardFn`、`TransitionActionFn` |
| 发送事件并推进状态 | [启动与停止](#启动与停止) · [事件与驱动](#事件与驱动) | `start`、`postEvent`、`processEvents`、`tick` |
| 处理成功、失败和超时 | [状态回调](#state) · [时间配置](#时间配置) | `onUpdate`、`onDone`、`onFail`、`onTimeout` |
| 在状态间共享数据 | [黑板](#blackboard) · [事件参数](#event) | `blackboard`、`localBlackboard`、`triggerEvent` |
| 丢弃上一轮任务迟到的结果 | [上下文](#statecontext) · [取消信号](#canceltoken) | `epoch`、`postEventIfCurrent`、`cancelToken` |
| 请求切换并确认结果 | [任务切换与回执](#任务切换与回执) | `switchTask`、`switchTaskAsync`、`isPreempting` |
| 诊断状态为何没有变化 | [状态查询与导出](#状态查询与导出) · [观测器](#hooks) | `currentState`、`availableEvents`、`onTransitionRejected` |

想了解父子状态的匹配顺序和抢占机制，可继续阅读[系统架构](architecture.md)。使用 Python 时可直接查阅 [Python 接口](python_api.md) 或[对照两种语言的调用](#从-python-使用核心)。

## 普通 C++ 项目接入

需要 CMake 3.16 或更高版本、支持 C++14 的编译器和系统线程库。CMake 目标会传递 `include` 目录、`cxx_std_14` 和 `Threads::Threads`，使用 MSVC 时还会传递 `/utf-8`。源码入口是 `easy_sm_core/CMakeLists.txt`，无需安装 ROS 或构建其他包。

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

把[独立示例的 main.cpp](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/examples/standalone/main.cpp) 复制到应用的 `CMakeLists.txt` 旁。在应用目录执行以下命令。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

运行 `./build/my_app`，使用 Visual Studio 生成器时运行 `.\build\Release\my_app.exe`。输出应为 `idle -> running`。若 `build()` 返回空指针，先通过 [`builder.validate(&error_msg)`](#构建与校验) 定位错误。

### 安装后在多个项目中复用

从仓库根目录执行以下命令。`$PWD` 适用于 Bash 和 PowerShell。最后两行用仓库中的[独立示例工程](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/examples/standalone/CMakeLists.txt)验证安装结果。

```sh
cmake -S easy_sm_core -B build/core -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_SHARED_LIBS=OFF
cmake --build build/core --config Release
cmake --install build/core --config Release --prefix "$PWD/install/easy_sm_core"
cmake -S easy_sm_core/examples/standalone -B build/consumer -DEASY_SM_USE_PACKAGE=ON -DCMAKE_BUILD_TYPE=Release "-DCMAKE_PREFIX_PATH=$PWD/install/easy_sm_core"
cmake --build build/consumer --config Release
```

运行 `./build/consumer/easy_sm_demo`。使用 Visual Studio 生成器时，运行 `.\build\consumer\Release\easy_sm_demo.exe`。程序应输出 `idle -> running` 并以退出码 0 结束。

自己的应用可以使用下面的 `CMakeLists.txt`，配置时传入 `-DCMAKE_PREFIX_PATH=<绝对安装前缀>`。`EASY_SM_USE_PACKAGE` 仅用于上面示例工程切换两种接入方式。CMake 包当前版本为 `0.1.0`，它与 PyPI 发行包使用独立版本号。

```cmake
cmake_minimum_required(VERSION 3.16)
project(my_app LANGUAGES CXX)
find_package(easy_sm_core CONFIG REQUIRED)
add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE easy_sm_core::easy_sm_core)
```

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
| 事件入队成功，状态没有变化 | `postEvent()` 不启动工作线程。纯事件模式用 `processEvents()` 消费队列。需要 `onUpdate`、超时检测或推进异步抢占时定期调用 `tick()` |
| `build()` 返回空指针 | 先调用 [`validate(&error_msg)`](#构建与校验)，检查初始状态是否已注册、状态名是否重复、复合状态的初始子状态是否属于它 |
| 已出队，仍停留在原状态 | [`processEvents`](#事件与驱动) 统计取出的条目数。先确认事件名称和匹配层级，再检查守卫、拦截器、旧世代和内部转移 |
| `onTransition` 中读到上一步状态 | 观测通知早于进入目标和发布快照。回调中用 [`record.to_leaf`](#hooks) 查看本次目标 |
| `switchTaskAsync` 的结果未就绪 | 保持驱动线程运行。异步清理需要 [`tick()`](#任务切换与回执) 推进，可在主循环中用 `future.wait_for(std::chrono::seconds(0))` 检查 |

## 头文件索引

表中左列跳转到本页接口，右列打开仓库中的公开头文件。包含头文件时使用 `#include <easy_sm/core/builder.hpp>` 这样的路径。

| 模块 | 用途 | 头文件 |
|---|---|---|
| [Types](#types) | 状态标识、时间类型、内置事件与错误码 | [`types.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/types.hpp) |
| [Clock](#clock) | 注入稳态时钟或可控测试时钟 | [`clock.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/clock.hpp) |
| [Logger](#logger) | 设置日志级别与输出位置 | [`logger.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/logger.hpp) |
| [CancelToken](#canceltoken) | 通知后台工作取消并监听取消信号 | [`cancel_token.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/cancel_token.hpp) |
| [Blackboard](#blackboard) | 共享数据、局部作用域与变更订阅 | [`blackboard.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/blackboard.hpp) |
| [Event](#event) | 事件名称、优先级、来源与参数 | [`event.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/event.hpp) |
| [StateContext](#statecontext) | 读取回调上下文并提交异步结果 | [`state_context.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/state_context.hpp) |
| [State](#state) | 继承状态基类、定义复合状态与历史策略 | [`state.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/state.hpp) |
| [LambdaState](#lambdastate) | 为简单状态绑定生命周期回调 | [`lambda_state.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/lambda_state.hpp) |
| [TransitionRule](#transitionrule) | 设置条件、动作、匹配优先级与超时 | [`transition.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/transition.hpp) |
| [Hooks](#hooks) | 记录转移、观测错误或拦截转移 | [`hooks.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/hooks.hpp) |
| [TaskRegistry](#taskregistry) | 按类型创建状态并接入配置加载器 | [`task_registry.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/task_registry.hpp) |
| [GraphSnapshot](#graphsnapshot) | 导出 Mermaid、DOT 或自定义格式 | [`visualizer.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/visualizer.hpp) |
| [StateMachine](#statemachine) | 启动、发送事件、切换任务与查询当前状态 | [`state_machine.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/state_machine.hpp) |
| [StateMachineBuilder](#statemachinebuilder) | 注册状态和转移、检查状态图与创建实例 | [`builder.hpp`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/builder.hpp) |

## Types

`#include <easy_sm/core/types.hpp>`

`StateId` 和 `EventId` 都是字符串。`ExecutionEpoch` 是状态每次进入时分配的执行世代号，在同一台状态机中递增，不随 `reset()` 清零。不同状态机可能分配相同的数值。

### 类型别名

```cpp
namespace easy_sm {
namespace core {

using StateId = std::string;
using EventId = std::string;
using ExecutionEpoch = std::uint64_t;
using TimePoint = std::chrono::steady_clock::time_point;
using Duration = std::chrono::steady_clock::duration;

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
```

### 枚举类型

| 枚举名 | 底层类型 | 枚举值 | 语义说明 |
|---|---|---|---|
| `ErrorCode` | `std::int32_t` | [完整数值表](#错误码速查) | 用于引擎操作的结果和错误通知 |
| `EventPriority` | `std::uint8_t` | `Low = 0`, `Normal = 1`, `High = 2`, `Critical = 3` | [事件出队顺序与容量规则](#事件与驱动) |
| `UpdateResult` | `std::uint8_t` | `Idle = 0`, `Running`, `Succeeded`, `Failed` | `IState::onUpdate` 返回值。后两项触发[内置结果事件](#生命周期与历史)的投递 |
| `PreemptPolicy` | `std::uint8_t` | `RejectIfBusy = 0`, `Graceful`, `ForceImmediate` | 任务切换抢占策略 |
| `PreemptAck` | `std::uint8_t` | `Immediate = 0`, `AsyncCleanup` | `IState::onPreemptRequested` 返回的清理方式 |
| `PreemptCleanupStatus` | `std::uint8_t` | `InProgress = 0`, `CleanedUp`, `Failed` | `IState::onPreemptUpdate` 清理推进状态 |
| `HistoryMode` | `std::uint8_t` | `None = 0`, `Shallow`, `Deep` | 复合状态历史恢复策略 |
| `TransitionKind` | `std::uint8_t` | `External = 0`, `Internal`, `Local` | 状态转移语义（外部退出重入 / 内部动作 / 局部保活父状态） |

### 错误码速查

用 `errorCodeToString(code)` 获取错误码名称。每个返回值只描述当前操作，例如 `postEvent` 返回 `Ok` 表示已入队，最终目标要等状态机处理事件后再查询。

| 值 | `ErrorCode` 成员 | 含义和处理方法 |
|---|---|---|
| 0 | `Ok` | 当前操作成功 |
| 1 | `NotStarted` | 状态机未运行，或停止时仍有待处理的切换请求 |
| 2 | `AlreadyStarted` | 对运行中的状态机重复调用了 `start()` |
| 3 | `StateNotFound` | 检查初始状态、转移两端或任务目标是否已注册 |
| 4 | `DuplicateState` | 检查是否在不同分支重复使用了同一个状态 ID |
| 5 | `InvalidHierarchy` | 检查父子关系、初始子状态和环路 |
| 6 | `TransitionRejected` | 检查 `allow_direct_task_switch` 和拦截器的拒绝原因 |
| 7 | `PreemptRejected` | 任务正忙、状态拒绝抢占，或切换请求被强制切换覆盖 |
| 8 | `QueueFull` | 调整事件产生速率或驱动频率，检查是否有低优先级请求被挤出 |
| 9 | `TypeMismatch` | 值类型不匹配，读取黑板请查 [`tryGet` 等方法的返回约定](#blackboard) |
| 10 | `KeyNotFound` | 缺少键，检查键名和当前作用域 |
| 11 | `InvalidArgument` | 传入空标识、保留状态名、负时长或零队列容量等无效配置 |
| 12 | `Timeout` | 操作超时。状态驻留超时由[内置事件](#时间配置)报告 |
| 13 | `InternalError` | 检查重入调用及 [`onError`](#hooks) 提供的回调异常信息 |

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

}  // 结束 builtin 命名空间

inline const char* errorCodeToString(ErrorCode code) noexcept;

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
```

`StateMachineBuilder::validate()` 拒绝把 `"root"` 或 `"*"` 注册为状态 ID。前者标识隐式根节点，后者表示全局规则的源。`errorCodeToString` 遇到未识别数值时返回 `"Unknown"`。

## Clock

`#include <easy_sm/core/clock.hpp>`

平时开发**不需要**手动配置时钟，`StateMachineOptions::clock` 默认使用系统单调时钟 `SteadyClock`（ROS 2 下可在建图前通过 `RosStateMachineBridge::makeStateMachineOptions(...)` 注入支持仿真时间的 `RosClock`，桥接器不会替换已构建状态机的时钟）。只有写**免等待超时单元测试**时才需要注入 `std::make_shared<MockClock>()`：调用 `advance(std::chrono::seconds(3))` 瞬间快进时间，再调 `tick()` 就能立刻触发超时，不用 `sleep`。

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

两个实现均允许并发读取。`MockClock::setNow` 设置绝对时间，`advance` 累加时长。调整时钟不会自动驱动状态机。

## Logger

`#include <easy_sm/core/logger.hpp>`

**默认静默提示**：`StateMachineOptions::logger` 为空时默认使用 `NullLogger`（完全不输出任何控制台日志）。新手调试时如果希望看到状态机内部诊断、校验失败详情和 `ctx.logger()` 输出，记得传入 `std::make_shared<ConsoleLogger>(LogLevel::Info)`。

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

`ConsoleLogger` 同步保护日志级别和输出。`Debug` 与 `Info` 写入 `std::cout`，`Warn` 与 `Error` 写入 `std::cerr`。设置 `LogLevel::Off` 可关闭输出。

## CancelToken

`#include <easy_sm/core/cancel_token.hpp>`

把 `CancelSource` 理解成引擎手里握着的“取消开关”，把 `CancelToken` 理解成发给状态和工作线程的“只读取消指示灯”。应用代码通常不需要自己创建 `CancelSource`，只需在 [`StateContext`](#statecontext) 中取出 `ctx.cancelToken()` 传给后台线程，循环中查 `isCancelled()` 或用 `onCancel(cb)` 挂上硬件停止回调。取消依赖任务主动配合，阻塞的外部调用仍需自己的超时机制。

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

- 默认构造的令牌尚未关联取消源，`isCancelled()` 返回 `false`，`epoch()` 返回 `0`，`onCancel` 不注册回调。
- `CancelSource::cancel()` 可以重复调用。第一次调用会设置标志，在释放令牌内部锁后依次执行已注册的回调。单个回调的异常不会阻止后续回调。
- 令牌已经取消时，`onCancel(cb)` 会在注册线程同步调用 `cb` 一次。保持回调简短，避免阻塞取消方。

## Blackboard

`#include <easy_sm/core/blackboard.hpp>`

`Blackboard`（黑板）是线程安全、类型安全且带父子作用域的键值对容器，用来在状态之间传数据。新手记住三个入口就行：跨状态共享数据用 **`ctx.blackboard()`**（全局根黑板），仅本状态使用的临时数据用 **`ctx.localBlackboard()`**（默认进状态新建、退状态自动销毁，读不到会自动沿父状态往根黑板找），单次事件/切任务带来的参数看 **`ctx.triggerEvent()->payload`**（访问前先判空）。高频 `onUpdate` 中优先用不抛异常的 `tryGet` 或 `getOr`。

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

### 读取与作用域

| 调用 | 键存在且类型匹配 | 缺少键或类型不匹配 |
|---|---|---|
| `tryGet<T>(key, out)` | 复制值到 `out`，返回 `true` | 返回 `false`，保留 `out` |
| `getOr<T>(key, fallback)` | 返回值的副本 | 返回 `fallback` |
| `get<T>(key)` | 返回值的副本 | 抛出 `std::runtime_error` |
| `hasType<T>(key)` | 返回 `true` | 返回 `false` |

- `set` 与 `setGlobal` 按 `std::decay<T>::type` 保存值，显式传入左值引用时保存副本。若要读取 `std::string`，写入时使用 `set<std::string>("target", "A")`。直接传字符串字面量会存为 `const char*`。
- 查找在首次遇到键时停止。局部写入的 `double` 会遮蔽父层同名的 `int`，此时读取 `int` 会失败。`erase` 和 `clearLocal` 只影响当前作用域，移除遮蔽后父值重新可见。`keys(false)` 只列出本层键。
- `subscribe(key, cb)` 返回非零订阅 ID，空回调返回 `0`。只通知写入目标所在层的订阅者。`setGlobal` 写到根层，`erase` 和 `clearLocal` 不触发通知。
- 每层独立加锁。回调与被替换资源的析构都在解锁后执行。多个读写组成的业务操作需要调用方自行同步。`unsubscribe(id)` 不会撤回已复制待执行的回调。
- `dumpSummary()` 默认包含可见的父层键。常见数值和字符串可直接导出，自定义类型通过 `registerSerializer<T>` 注册全局转换器。

## Event

`#include <easy_sm/core/event.hpp>`

只发送名字时可用 `machine->postEvent("start")`。需要指明来源或携带参数时，用 `Event::make` 构造事件，传给 [`postEvent`](#事件与驱动)。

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

| 成员 | 行为 |
|---|---|
| `id` | 按名称匹配转移规则。构造函数是 `explicit`，字符串不会隐式构造 `Event` |
| `priority` | 决定同一队列中事件的出队顺序，默认 `Normal` |
| `source` | 记录事件来源。`StateMachine` 的字符串重载写入 `"external"`，`StateContext` 的重载包含状态名 |
| `payload` | 可选 [`Blackboard`](#blackboard) 共享指针。队列复制指针，提交后若继续修改，读取方可能看到更新的值 |
| `timestamp` | `Event::make` 使用 `TimePoint()`，提交时由时钟补上当前时刻。自定义非零时间戳会保留 |

## StateContext

`#include <easy_sm/core/state_context.hpp>`

状态回调通过 `StateContext&` 读取本轮执行信息。需要把结果从异步线程送回来时，按值拷贝上下文和 `ctx.epoch()`，检查 [`CancelToken`](#canceltoken) 后再调用 `postEventIfCurrent`。不要在回调结束后继续使用原引用。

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

| 方法 | 读取或提交的内容 |
|---|---|
| `stateId()`、`activeStatePath()` | 当前回调对应的状态 ID 和创建上下文时的路径快照。进入父状态时，子状态可能还没进入 |
| `triggerEvent()` | 触发本次回调的事件，初次启动或普通周期更新时可为空。先判空再访问 `payload` |
| `epoch()`、`cancelToken()` | 本次进入的世代号和取消信号。重新进入同名状态会分配新世代 |
| `now()`、`timeInState()` | 按注入时钟读取当前时刻和本状态的驻留时长 |
| `blackboard()`、`localBlackboard()` | [根黑板和局部作用域](#读取与作用域)的引用 |
| `postEvent(id)` | 提交一条普通事件。来源为 `"state:" + stateId()`，状态名为空时为 `"state"` |
| `postEventIfCurrent(epoch, id)` | 仅当该世代仍活跃且入队成功时返回 `true`。按[事件驱动规则](#事件与驱动)出队时再次校验 |

上下文通过弱引用连接状态机。停机期间或接收端已经销毁时，`postEvent` 返回 `ErrorCode::NotStarted`，`postEventIfCurrent` 返回 `false`。若机器已重启，普通 `postEvent` 仍可能投递到新一轮任务，因此异步结果应带上世代号。

独立构造 `StateContext` 时，缺省的根黑板、时钟和日志器分别使用 `Blackboard::createRoot()`、`SteadyClock` 和 `NullLogger`。未指定局部作用域时，局部与根黑板指向同一对象。

## State

`#include <easy_sm/core/state.hpp>`

定义状态时按复杂度三选一：几行简单回调直接用 [`builder.addLambdaState`](#lambdastate)；需要保存成员变量、硬件句柄或实现两阶段抢占收尾时继承 **`StateBase`** 并用 `builder.addState` 注册；需要把一组子状态包起来共享父规则或开启历史续传时，用 [`builder.addCompositeState`](#构建与校验) 或继承 **`CompositeState`**。一般无需直接从纯虚接口 `IState` 继承。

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

### 生命周期与历史

| 回调 | 调用时机 | 返回值或注意事项 |
|---|---|---|
| `onEnter(ctx)` | 进入时从父状态到子状态 | 初始化本轮数据，同一对象可能多次进入 |
| `onUpdate(ctx, dt)` | 正常 `tick()` 的更新阶段，从父到子 | `dt` 是两次 `tick()` 的时间差。初次从 `start()` 计时 |
| `onExit(ctx)` | 退出时从子状态到父状态 | 释放本轮数据。此时当前世代已失效 |
| `isPreemptable(ctx)` | 非强制的直接任务切换前 | `false` 拒绝切换。事件转移使用[守卫或拦截器](#守卫与动作) |
| `onPreemptRequested(ctx, reason)` | 协作式切换发出取消信号后 | 返回 `Immediate` 立即退出，或返回 `AsyncCleanup` 请求后续清理 |
| `onPreemptUpdate(ctx, dt)` | 异步清理阶段的 `tick()` | `InProgress` 继续等待，`CleanedUp` 结束，`Failed` 报告错误后结束该状态的清理 |

`onUpdate` 返回 `Idle` 或 `Running` 时不会生成结果事件。`Succeeded` 和 `Failed` 分别尝试投递内置成功或失败事件，可分别用 `builder.onDone(from, to)` 和 `builder.onFail(from, to)` 处理。C++ 的 `onUpdate` 抛异常会触发 `onError`，本轮按 `Failed` 处理。

进入复合状态时，`HistoryMode::None` 从初始子状态开始，`Shallow` 恢复上次直接子状态并按该子状态自己的规则继续，`Deep` 恢复到上次活跃的叶子。初次进入或清空历史后都从初始子状态开始。

## LambdaState

`#include <easy_sm/core/lambda_state.hpp>`

`builder.addLambdaState("idle", nullptr)` 创建无需额外行为的状态。传入配置函数时，构建器会立即调用该函数注册回调，真正的 `onEnter`、`onUpdate`、`onExit` 在状态机运行时执行。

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

  // 已绑定的回调会转发执行，缺省时调用 StateBase 实现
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

`preemptable(false)` 固定拒绝非强制直接切换，也可传入读取 `const StateContext&` 的判断函数。布尔重载仅接受 `bool`，避免无捕获 Lambda 或函数指针被隐式转成布尔值。

## TransitionRule

`#include <easy_sm/core/transition.hpp>`

`builder.addTransition(from, event, to, guard, action)` 创建外部转移。需要内部转移、局部转移、规则优先级或说明文字时，改用 `builder.addTransition(TransitionRule{...})`。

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

### 守卫与动作

一个事件可以对应多条规则。**事件优先级** `Event::priority` 决定先取出哪条事件，**规则优先级** `TransitionRule::priority` 决定拿到事件后先尝试同一层的哪条规则。

1. 先检查源为 `"*"` 的全局规则。使用当前叶子的上下文。
2. 再从叶子逐层向父状态查找。引擎自动生成的成功、失败和超时事件改从生成事件的状态开始，避免子状态误处理父状态的结果。
3. 每层优先检查数值较大的规则，同优先级按注册顺序检查。守卫返回 `false` 时继续尝试其他候选。C++ 守卫抛异常会触发 `onError`，随后按 `false` 处理。
4. 一旦某个守卫通过，就检查[拦截器](#hooks)。拦截器拒绝时结束本次匹配，即使还有备用规则也不会执行。

| `kind` | 生命周期 | `action` 看到的上下文 |
|---|---|---|
| `External` | 退出源状态，再进入目标。自转移也会退出并重新进入 | 源退出后仍活跃的最深祖先。全部退出时为 `root`，`epoch()` 为 `0` |
| `Local` | 从复合状态转向它的后代时保留复合状态，切换其内部路径 | 退出必要节点后仍活跃的最深祖先，无保留状态时为 `root` |
| `Internal` | 不退出、不重入，保留计时、局部黑板和世代号 | 命中规则的状态，全局规则对应当前叶子 |

**示例**　守卫从黑板读取电量。第一次发送 `go` 时电量为 15，守卫返回 `false`，备用规则让状态机进入充电状态。电量升至 80 后再次发送 `go`，守卫允许出发。将下面的程序保存为 `main.cpp`，按[源码接入步骤](#在应用中编译源码)构建，运行会输出 `charging -> moving`。

```cpp
#include <iostream>
#include <easy_sm/core/builder.hpp>

// 演示同一事件先检查守卫，再尝试备用转移
int main() {
  using namespace easy_sm::core;

  // 从根黑板读取电量，缺少数据时按零处理
  const auto enough_power = [](const StateContext& ctx, const Event&) {
    return ctx.blackboard().getOr<int>("battery", 0) >= 30;
  };

  // 电量足够时直接出发，否则先充电
  StateMachineBuilder builder;
  builder.addLambdaState("idle", nullptr)
      .addLambdaState("moving", nullptr)
      .addLambdaState("charging", nullptr)
      .setInitialState("idle")
      .addTransition("idle", "go", "moving", enough_power)
      .addTransition("idle", "go", "charging")
      .addTransition("charging", "go", "moving", enough_power);

  // 分两次投递同名事件，比较处理后的状态
  auto machine = builder.build();
  if (!machine || machine->start() != ErrorCode::Ok) return 1;
  machine->blackboard()->set("battery", 15);
  if (machine->postEvent("go") != ErrorCode::Ok) return 1;
  machine->processEvents();
  std::cout << machine->currentState() << " -> ";

  machine->blackboard()->set("battery", 80);
  if (machine->postEvent("go") != ErrorCode::Ok) return 1;
  machine->processEvents();
  std::cout << machine->currentState() << '\n';
  return machine->stop() == ErrorCode::Ok ? 0 : 1;
}
```

### 时间配置

通过 `addState`、`addLambdaState` 或 `addCompositeState` 的最后一个参数传入 `StateConfig`。两种时长都使用 `std::chrono`，负数会导致 `validate()` 返回 `InvalidArgument`。

| 成员 | 默认值 | 行为 |
|---|---|---|
| `timeout` | `Duration::zero()` | 设为正值后由 `tick()` 检查驻留时间。达到阈值时尝试提交 `builtin::kEventStateTimeout`，每次进入最多成功入队一次。用 `builder.onTimeout(from, to)` 添加处理规则 |
| `preempt_timeout` | `std::chrono::seconds(5)` | 协作式清理的宽限期。若多个状态同时请求异步清理，本轮使用其中的最大时长 |
| `isolate_local_blackboard` | `true` | 每次进入创建新的局部黑板。设为 `false` 时复用父级作用域，顶层状态复用根黑板 |

注册 `builder.onTimeout` 只设置转移规则。要让驻留计时生效，还需配置 `timeout` 并持续调用 [`tick()`](#事件与驱动)。

## Hooks

`#include <easy_sm/core/hooks.hpp>`

两个钩子职责完全相反，别用混：**`IStateMachineObserver` 是“只读监控摄像头”**，用来打日志、埋点、发 ROS 话题，只能旁听不能阻断转移；**`ITransitionInterceptor` 是“全局安检闸机”**，在守卫通过后拥有一票否决权（例如安全门未关就拦截一切运动转移）。通过 `builder.addObserver` / `machine->addObserver` 和 `addInterceptor` 挂载，移除时传回先前注册的同一个共享指针。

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

| 回调 | 使用时机 |
|---|---|
| `beforeTransition` | 守卫通过后调用，返回 `InterceptDecision{false, "reason"}` 拒绝本次转移。抛异常会报告 `InternalError` 并拒绝。直接任务切换的 `ForceImmediate` 策略跳过拦截器 |
| `onTransition` | 转移动作执行后通知。外部和局部转移此时还没进入目标，也没发布新快照。需要目标叶子时用 `record.to_leaf` |
| `onTransitionRejected` | 记录守卫均未通过、拦截器拒绝或调度阶段拒绝抢占等原因。没有任何同名规则时不产生这条记录 |
| `onStateEnter`、`onStateExit` | 在对应状态的进入或退出回调后通知，可用于记录每一层状态的变化 |
| `onPreemptStart` | 直接任务切换开始时提供当前叶子、目标叶子和切换原因 |
| `onTimeout` | 收到驻留超时事件入队成功或抢占清理超时的通知。与 `builder.onTimeout` 注册的驻留超时转移规则用途不同 |
| `onError` | 接收错误码和说明。外部线程调用 `postEvent`、`postEventIfCurrent`、`switchTask` 或 `switchTaskAsync` 也可能触发，处理共享数据时需要同步 |

除 `onError` 外，观测器通知随生命周期和驱动步骤串行执行。观测器抛出的异常会被捕获，不能用它阻断转移。

## TaskRegistry

`#include <easy_sm/core/task_registry.hpp>`

如果在 C++ 代码里直接用 `StateMachineBuilder` 硬编码状态图，**完全用不到本节**。只有当你希望从 YAML/JSON 等外部配置文件按类型名动态拼装状态机时，才用 `TaskRegistry` 注册状态工厂，再通过 `instantiate(type_name, id, init_params)` 创建实例交给 [`builder.addState`](#statemachinebuilder)。`IConfigLoader` 是给外部配置解析器预留的统一接口，具体文件格式由应用自行实现。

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

`registerStateType<StateT>` 要求 `StateT` 继承 `IState`。工厂在编译期依次检查以下构造方式并采用第一个可用项。

1. `StateT(const StateId&, const Blackboard&)`
2. `StateT(const StateId&)`
3. `StateT()`

同名注册会替换工厂。空类型名和空工厂会被忽略，`instantiate` 找不到对应类型时返回 `nullptr`。注册表在加锁后查找工厂，释放锁后再调用 `create`。若多个线程共用一个工厂，工厂需要自行保护内部可变数据。

## GraphSnapshot

`#include <easy_sm/core/visualizer.hpp>`

`machine->exportGraph(MermaidExporter{})` 返回 Mermaid 状态图文本，`machine->exportGraph(DotExporter{})` 返回 Graphviz DOT 文本。两者都可以包含当前活跃路径。自定义导出器实现 `IGraphExporter::exportGraph` 即可。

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

`GraphSnapshot::states` 为状态列表，`transitions` 只含转移的结构和描述。守卫与动作等 C++ 可调用对象不写入快照。运行时 `active_path` 以 `root` 开头，停止时为空。

- `MermaidOptions::show_history_notes` 控制浅历史 `[H]` 和深历史 `[H*]` 标记，`highlight_active` 控制活跃状态高亮。
- `DotOptions::rankdir` 默认 `"TB"`，可设为 `"LR"` 从左向右布局。导出器会为层次状态生成子图。
- 状态名中的 `/`、数字开头等情况会生成适合渲染的标识符，显示标签保留原始名称。

## StateMachine

`#include <easy_sm/core/state_machine.hpp>`

由 [`StateMachineBuilder::build()`](#构建与校验) 创建，支持移动，禁止拷贝。应用负责调用驱动方法。`StateMachineOptions` 的队列容量默认为 256，允许直接切换任务。未注入的时钟、日志器和黑板分别使用 `SteadyClock`、`NullLogger` 和新建的根黑板。

[启动与停止](#启动与停止) · [事件与驱动](#事件与驱动) · [任务切换与回执](#任务切换与回执) · [状态查询与导出](#状态查询与导出)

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

### 启动与停止

| 调用 | 执行结果 | 特殊情况 |
|---|---|---|
| `start()` | 沿初始状态路径进入叶子，正常返回 `Ok` | 已运行返回 `AlreadyStarted`，在步进回调内重入返回 `InternalError` |
| `stop()` | 记录复合状态历史、退出活跃状态并清空事件队列，返回 `Ok` | 未运行返回 `NotStarted`。再次启动仍从设置的初始状态进入，途经的复合状态按历史策略恢复 |
| `reset()` | 停止并清除历史与计时，允许重复调用 | 保留状态图、根黑板和世代计数，需重新调用 `start()` |
| `isRunning()` | 查询当前是否已启动 | 请求停止后即可变为 `false`，退出回调可能仍在执行 |

状态回调内调用 `stop()` 或 `reset()` 会先阻止继续投递，清理延迟到最外层步进结束。停止、重置或析构时，未处理的异步切换请求以 `NotStarted` 结束。

### 事件与驱动

典型顺序为 `start()` → `postEvent("start")` → `processEvents()` → `currentState()`。持续运行的任务通常在主循环中调用 `tick()`，其他线程可随时提交事件。

| 调用 | 返回值 | 处理范围 |
|---|---|---|
| `postEvent(event)` 或 `postEvent(id, priority)` | `ErrorCode` | 仅提交到队列。未启动返回 `NotStarted`，满队时普通事件返回 `QueueFull` |
| `postEventIfCurrent(epoch, event)` | `bool` | 先检查当前机器中的世代号，再尝试入队。零、过期、停机或入队失败返回 `false`。即使入队成功，出队时也会再次检查 |
| `processEvents(max_events = 64)` | `std::size_t` | 返回取出的条目数，包括未匹配和出队时已过期的事件。不会执行周期更新、检查驻留时间或推进异步清理 |
| `tick()` | `ErrorCode` | 正常返回 `Ok`。初次消费至多 64 条，正常更新时先从叶子向上检查超时，再从父到子更新，最后再消费至多 64 条 |
| `setWakeupCallback(cb)` | `void` | 外部提交成功并释放队列锁后，由提交线程同步调用。适合通知事件循环。引擎生成的成功、失败和超时事件不调用此回调 |

- `processEvents` 在停机或驱动中重入时返回 `0`。`tick` 在停机时返回 `NotStarted`，运行时重入返回 `Ok` 且不执行嵌套步进。回调内可用 `ctx.postEvent` 提交后续事件。
- 优先级从高到低为 `Critical`、`High`、`Normal`、`Low`，同级按先入先出处理。`max_event_queue_size` 必须大于零。达到容量时，`Critical` 优先挤出最低非空普通优先级中最早的条目。队列全为 `Critical` 时仍会继续接收，长度可超过配置值。
- `Critical` 影响排队顺序，事件仍需通过守卫和拦截器。若匹配外部或局部转移，可以覆盖正在清理的旧任务。入队成功并不能证明硬件动作已执行。

### 任务切换与回执

`switchTask(target, policy, task_params, reason)` 返回提交结果，`switchTaskAsync(...)` 返回 `std::future<ErrorCode>` 供调用方取得最终结果。两者都以目标状态 ID 直接请求切换，无需为该请求另建普通转移规则。`task_params` 作为触发事件的 `payload` 传入，`reason` 用于抢占通知和转移记录。

| `PreemptPolicy` | 队列优先级 | 调度行为 |
|---|---|---|
| `RejectIfBusy` | `High` | 正在异步抢占时立即拒绝，调度时还会检查上一轮更新是否为 `Running`、拦截器与待退出状态是否允许抢占 |
| `Graceful`（默认） | `High` | 检查拦截器和可抢占性，可等待协作式清理 |
| `ForceImmediate` | `Critical` | 仍需驱动出队。跳过拦截器、可抢占性检查与异步清理等待，发出取消信号后执行切换 |

#### switchTaskAsync

不要在唯一的驱动线程提交后立即阻塞等待。保留 `future`，在主循环推进 `tick()` 后用 `future.wait_for(std::chrono::seconds(0))` 检查。返回 `std::future_status::ready` 时读取一次 `future.get()`。

- **提交阶段**　未启动返回 `NotStarted`，`allow_direct_task_switch == false` 返回 `TransitionRejected`。空目标、`root` 或未知状态返回 `StateNotFound`。非强制切换还可能因为队列已满返回 `QueueFull`。
- **执行阶段**　拦截器拒绝对应 `TransitionRejected`，任务正忙或不允许抢占对应 `PreemptRejected`。请求被挤出队列时回执为 `QueueFull`。被新的强制切换覆盖的旧抢占请求与被清除的更早非紧急切换请求返回 `PreemptRejected`。
- **清理阶段**　`isPreempting()` 为真时仅消费 `Critical` 条目，暂停普通更新。调用 `tick()` 推进 `onPreemptUpdate`。某一状态清理失败时通知 `onError`，宽限期耗尽时通知 `onTimeout`。引擎仍可完成切换，`Ok` 表明目标路径已进入并发布快照。需要确认资源释放结果时另行检查[观测通知](#hooks)和底层操作。

以下完整程序从 `idle` 直接请求进入 `charging`。两个状态都不需要异步清理，所以一次 `tick()` 就能完成切换。预期输出为 `idle -> charging`。

```cpp
#include <easy_sm/core/builder.hpp>
#include <chrono>
#include <future>
#include <iostream>

// 分别检查请求提交时的状态和驱动后的最终回执
int main() {
  using namespace easy_sm::core;
  StateMachineBuilder builder;  // 两个状态之间没有普通事件规则
  builder.addLambdaState("idle", nullptr)
      .addLambdaState("charging", nullptr)
      .setInitialState("idle");
  auto sm = builder.build();  // 应用控制驱动周期
  if (!sm || sm->start() != ErrorCode::Ok) return 1;

  auto receipt = sm->switchTaskAsync("charging");  // 先入队，等待下一次调度
  std::cout << sm->currentState() << " -> ";
  if (sm->tick() != ErrorCode::Ok) return 1;
  if (receipt.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
    return 1;  // 含异步清理的实际任务应在以后各周期继续查询
  }
  if (receipt.get() != ErrorCode::Ok) return 1;
  std::cout << sm->currentState() << '\n';
  return sm->stop() == ErrorCode::Ok ? 0 : 1;
}
```

### 状态查询与导出

查询方法读取最近发布的路径快照或已注册的拓扑。调用方可在其他线程查询，不必等待当前驱动步骤结束。若转移正在执行，读取到的可能仍是上一次快照，多次查询之间也可能发生新的转移。

| 方法 | 返回内容 | 未启动或停机后 |
|---|---|---|
| `name()` | `StateMachineOptions::name` 指定的名称，默认 `"easy_sm"` | 仍可查询 |
| `currentState()`、`currentLeafState()` | 当前叶子状态 ID，二者等价 | 空字符串 |
| `activeStatePath()` | 从 `root` 到叶子的 ID 列表 | 空列表 |
| `timeInState()` | 当前叶子驻留时长，可用 `std::chrono::duration_cast` 转换单位 | `Duration::zero()` |
| `availableEvents()` | 从叶子向上收集并去重，最后补入全局事件名。只列候选，不求值守卫，顺序与匹配优先级不同 | 空列表 |
| `registeredStates()` | 按注册顺序列出所有非根状态 | 仍可查询 |
| `blackboard()` | 根黑板的共享指针 | 仍可读写 |
| `exportGraph(exporter)` | [完整拓扑与高亮路径](#graphsnapshot)的文本 | 仍可导出，不高亮活跃状态 |

## StateMachineBuilder

`#include <easy_sm/core/builder.hpp>`

构建器按调用顺序收集状态和规则。配置方法返回构建器自身的引用，可以链式调用。`build()` 校验整个状态图，成功时返回 `std::unique_ptr<StateMachine>`，仍需显式 [`start()`](#启动与停止)。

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

### 构建与校验

| 方法 | 关键参数和前置条件 |
|---|---|
| `addState(state, parent, cfg)` | 注册 `std::shared_ptr<IState>`，省略 `parent` 时挂在隐式根状态下 |
| `addLambdaState(id, configure, parent, cfg)` | `configure` 接收 [`LambdaState&`](#lambdastate)，无回调时可传 `nullptr` |
| `addCompositeState(id, initial_child, history, parent, cfg)` | `initial_child` 必须是该复合状态的直接子状态，并且要单独注册 |
| `setInitialState(id)` | 指定启动目标。状态 ID 区分大小写，在整台机器内唯一。含 `/` 的 ID 也需要通过 `parent` 建立父子关系 |
| `addTransition(from, event, to, guard, action)` | 默认外部转移。可改为传入完整 [`TransitionRule`](#transitionrule) |
| `addGlobalTransition(event, to, guard, action, priority)` | 使用源 `"*"`，先于局部候选规则检查 |
| `onDone`、`onFail`、`onTimeout` | 注册内置成功、失败和驻留超时事件的处理规则。每个方法都可附带守卫和动作 |
| `validate(&error_msg)` | 返回 `ErrorCode`。失败时在 `error_msg` 写入首个错误的详情，成功时清空该字符串 |
| `build()` | 自动校验，失败时返回 `nullptr`。若构建时注入了日志器，会同时输出校验诊断 |

构建完成后再修改构建器不会改变已建机器的状态图。重复调用 `build()` 会复用已注册的状态对象和显式传入的共享依赖。若每个实例都应独占状态成员，分别创建状态对象。

### 校验错误

| 校验项 | 失败条件 | `ErrorCode` |
|---|---|---|
| 队列和时间配置 | `max_event_queue_size == 0`、`timeout` 或 `preempt_timeout` 为负 | `InvalidArgument` |
| 状态非空 | 未注册任何状态 | `StateNotFound` |
| 状态对象或标识 | 空状态指针、空 ID、保留 ID `"root"` 或 `"*"` | `InvalidArgument` |
| 重复状态 | 同一 ID 注册多次 | `DuplicateState` |
| 初始状态 | 未设或为空 | `InvalidArgument` |
| 初始状态 | 指向未注册的 ID，包括 `"root"`、`"*"` | `StateNotFound` |
| 层次关系 | 父状态无效、父子链有环、复合状态未继承 `CompositeState`、未选定合法的直接初始子状态 | `InvalidHierarchy` |
| 转移字段 | 空事件、空源、外部或局部转移目标为空、内部转移的非空目标与源不同 | `InvalidArgument` |
| 转移引用 | 源未注册且不是 `"*"`，或外部、局部转移指向未注册的目标 | `StateNotFound` |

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
