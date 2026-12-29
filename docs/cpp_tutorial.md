# C++ 入门教程

[文档首页](index.md) · [核心概念](concepts.md) · [接口索引](api.md) · [C++ API](core_api.md) · [编译与链接排错](core_api.md#常见问题)

本教程从零 ROS 依赖的普通 C++14 应用开始，带你走完四件事：让第一个事件驱动状态切换、用 `tick()` 跑周期更新、给巡检加上断点续传（深历史），以及加入条件守卫、事件参数与全局急停。

每段 `main.cpp` 都是可以独立编译运行的完整程序。完成第一节后可以沿用同一份 `CMakeLists.txt`，逐次替换 `main.cpp` 重新构建体验。

> 还不熟悉“入队 vs 驱动”“复合状态”“黑板”等术语？先花 5 分钟看 [核心概念与入门导读](concepts.md) 再往下读会非常顺畅。

## 准备工程

准备 CMake 3.16 或更新版本、支持 C++14 的编译器和系统线程库。**无需安装 ROS 2、Python 或 GTest**。已经下载仓库的读者也可以先构建仓库自带的 [独立示例](https://github.com/dmouD/Easy-statemachine/tree/main/easy_sm_core/examples/standalone)。

在自己的工程中，将仓库里的 `easy_sm_core` 整个目录放入 `third_party`，保留其中的 `cmake`、`include` 和 `src` 等子目录：

```text
my_app/
├── CMakeLists.txt
├── main.cpp
└── third_party/
    └── easy_sm_core/
        ├── CMakeLists.txt
        └── ...
```

把以下内容保存为 `my_app/CMakeLists.txt`：

```cmake
cmake_minimum_required(VERSION 3.16)
project(my_app LANGUAGES CXX)

add_subdirectory(third_party/easy_sm_core EXCLUDE_FROM_ALL)
add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE easy_sm_core::easy_sm_core)
```

`easy_sm_core::easy_sm_core` 会自动传递头文件目录、最低 C++14 语言标准和线程库依赖。如果有多个项目共用一份库，请按 [安装后复用](core_api.md#安装后在多个项目中复用) 配置 `find_package`。

## 第一个程序

用 `easy_sm_core` 跑起一个状态机永远是 4 步：**注册状态和规则 → `validate()` 校验并 `build()` → `start()` 启动 → 投递事件并驱动**。

把以下代码保存为 `my_app/main.cpp`（只需 `#include <easy_sm/core/builder.hpp>` 即可拿到常用核心类）：

```cpp
#include <easy_sm/core/builder.hpp>
#include <iostream>
#include <memory>
#include <string>

// 构建两个状态，投递事件后检查队列与当前叶子
int main() {
  using namespace easy_sm::core;
  StateMachineBuilder builder;  // 保存状态、初态和转移规则
  builder.addLambdaState("idle", nullptr)
      .addLambdaState("running", nullptr)
      .setInitialState("idle")
      .addTransition("idle", "start", "running");

  std::string message;  // 输出配置错误的具体原因
  if (builder.validate(&message) != ErrorCode::Ok) {
    std::cerr << message << '\n';
    return 1;
  }
  auto sm = builder.build();  // 应用持有并驱动状态机
  if (!sm || sm->start() != ErrorCode::Ok) return 1;

  if (sm->postEvent("start") != ErrorCode::Ok) return 1;
  std::cout << sm->currentState() << " -> ";
  sm->processEvents();
  std::cout << sm->currentState() << '\n';
  return sm->stop() == ErrorCode::Ok ? 0 : 1;
}
```

在 `my_app` 目录下执行以下命令（MSVC 用户使用 Visual Studio 开发者 PowerShell）：

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

| 生成器和平台 | 运行命令 |
|---|---|
| Linux 或 macOS 的 Makefiles、Ninja | `./build/my_app` |
| Windows 的 Ninja | `.\build\my_app.exe` |
| Visual Studio 多配置生成器 | `.\build\Release\my_app.exe` |

程序输出以下一行：

```text
idle -> running
```

### 读懂这段代码里的 3 个语义要点

1. **为什么 `addLambdaState("idle", nullptr)` 里传 `nullptr`？** `addLambdaState` 的第二个参数用来给状态绑定进入/更新/退出回调；如果这个状态只是占位、暂时不需要回调，传 `nullptr` 即可。复杂状态（有成员变量、硬件句柄或异步抢占收尾）建议继承 [`StateBase`](core_api.md#state) 再用 `addState(...)` 注册。
2. **为什么要先调 `builder.validate(&message)`？** 如果忘了 `setInitialState`、拼错了转移里的状态名，或者用了保留名 `"root"` / `"*"`，`build()` 会直接返回空指针 `nullptr`；提前调 `validate(&message)` 可以立刻打印出具体错在哪里。
3. **为什么第一处 `currentState()` 还是 `idle`？** 因为 C++ 的 [`postEvent`](core_api.md#事件与驱动) **只负责把事件放进信箱（队列）**，不会偷偷启动后台线程。只有执行 `processEvents()`（拆信消费）后，状态才真正切到 `running`。把事件名换成 `"unknown"` 再试一次，会得到 `idle -> idle`（事件被取出但没有匹配规则，状态不变）。

## 周期更新

实际控制程序往往有一个固定频率的主循环（比如 20 Hz），每隔一段时间调用一次 `tick()`。每个状态最多有三个常用生命周期回调：

| 回调 | 触发时机 | 常见用途 |
|---|---|---|
| `onEnter(StateContext& ctx)` | 刚进入该状态时调用一次 | 读取进入参数、重置计数器、下发启动命令 |
| `onUpdate(StateContext& ctx, Duration dt)` | 每次 `tick()` 时调用 | 检查传感器、推进计数，并通过返回值告诉引擎任务是否结束 |
| `onExit(StateContext& ctx)` | 离开该状态、调用 `stop()` / `reset()` 或状态机析构时调用一次 | 停车、释放句柄、收尾清理 |

`onUpdate` 的 4 种返回值自带“自动流转”语义：

- `UpdateResult::Idle`（默认）：空闲，无需周期推进；
- `UpdateResult::Running`：任务还在执行中（同时标记状态机“正忙”，会影响 `RejectIfBusy` 切换策略）；
- `UpdateResult::Succeeded`：任务成功完成，引擎自动投递内置成功事件，命中 **`builder.onDone(...)`** 规则；
- `UpdateResult::Failed`：任务执行失败，引擎自动投递内置失败事件，命中 **`builder.onFail(...)`** 规则。

下面用两次更新模拟一个扫描任务，第一次返回 `Running`，第二次返回 `Succeeded`，由 `onDone` 自动跳到 `done`：

```cpp
#include <easy_sm/core/builder.hpp>
#include <iostream>

// 模拟一个需要两个周期才能完成的任务
int main() {
  using namespace easy_sm::core;
  StateMachineBuilder builder;  // 配置任务与结束状态
  builder.addLambdaState("scan", [](LambdaState& state) {
    // 每次进入 scan 时都使用新的局部黑板
    state.onUpdate([](StateContext& ctx, Duration) {
      auto& data = ctx.localBlackboard();  // 当前扫描的局部数据
      const int count = data.getOr<int>("count", 0) + 1;  // 更新次数
      data.set("count", count);
      return count < 2 ? UpdateResult::Running : UpdateResult::Succeeded;
    });
  });
  builder.addLambdaState("done", nullptr)
      .setInitialState("scan")
      .onDone("scan", "done");

  auto sm = builder.build();  // 由应用的控制循环驱动
  if (!sm || sm->start() != ErrorCode::Ok) return 1;
  for (int step = 0; step < 2; ++step) {
    if (sm->tick() != ErrorCode::Ok) return 1;
    std::cout << sm->currentState() << '\n';
  }
  return sm->stop() == ErrorCode::Ok ? 0 : 1;
}
```

再次运行 `cmake --build build --config Release` 并执行程序：

```text
scan
done
```

### 读懂 `tick()` 与两种黑板

- **为什么不能用 `processEvents()` 代替 `tick()`？** 如果只调 `processEvents()`，程序会一直停在 `scan`——因为只有 `tick()` 会检查驻留超时、调用 `onUpdate` 并立即消费刚产生的成功/失败/超时事件。实际项目中应让 `onUpdate` 快速返回，耗时操作交给工作线程。
- **`ctx.localBlackboard()` vs `ctx.blackboard()`**：
  - `ctx.localBlackboard()` 是当前状态的“草稿纸”：默认每次进入状态自动新建、离开自动销毁，所以第二次再进 `scan` 时 `count` 会自动从 0 重新开始。查找某个键时如果局部没有，会自动往父状态和全局查找。
  - `ctx.blackboard()` 是整台状态机共享的“全局白板”（根黑板）：放跨状态共享的电量、航点号等数据，`stop()` 和 `reset()` 都不会自动清空它。
  - **小坑提醒**：往黑板存字符串字面量时请显式写 `data.set<std::string>("mode", "fast")`，否则 `"fast"` 会存成 `const char*`，后面用 `getOr<std::string>` 读取会因类型不匹配返回默认值。
- **超时怎么配？** 在 `addState` 第 3 个参数或 `addLambdaState` 第 4 个参数传入 `StateConfig(std::chrono::seconds(5))`，再配一条 `builder.onTimeout("scan", "timeout_handler")` 即可在驻留满 5 秒后自动流转。

## 恢复巡检

`patrol` 是一个复合状态（父状态），里面装了 `moving` 和 `checking` 两个子状态。把低电量规则 `low -> charging` 挂在父状态 `patrol` 上后，无论当前处于 `moving` 还是 `checking`，收到 `low` 都会自动向上“冒泡”命中父状态规则，不用在每个子状态里重复写一遍。

C++ 的状态标识在整台机器内全局唯一，父子关系由 `addState` 的第 2 个参数或 `addLambdaState` 的第 3 个参数 `parent` 指定：

```cpp
#include <easy_sm/core/builder.hpp>
#include <iostream>

// 记录中断位置，回充后返回原来的检查步骤
int main() {
  using namespace easy_sm::core;
  StateMachineBuilder builder;  // 定义巡检与充电两条分支
  builder.addCompositeState("patrol", "moving", HistoryMode::Deep)
      .addLambdaState("moving", nullptr, "patrol")
      .addLambdaState("checking", nullptr, "patrol")
      .addLambdaState("charging", nullptr)
      .setInitialState("patrol")
      .addTransition("moving", "arrive", "checking")
      .addTransition("patrol", "low", "charging")
      .addTransition("charging", "full", "patrol");

  auto sm = builder.build();  // 启动时沿初始子状态进入 moving
  if (!sm || sm->start() != ErrorCode::Ok) return 1;
  std::cout << sm->currentState() << '\n';
  const char* events[] = {"arrive", "low", "full"};  // 到达、缺电、充满
  for (const auto* event : events) {
    if (sm->postEvent(event) != ErrorCode::Ok) return 1;
    sm->processEvents();
    std::cout << sm->currentState() << '\n';
  }
  return sm->stop() == ErrorCode::Ok ? 0 : 1;
}
```

替换 `main.cpp` 后重新构建并运行，最后一行应为 `checking`：

```text
moving
checking
charging
checking
```

- 将 `HistoryMode::Deep` 改为 `HistoryMode::None`，最后一行会变成 `moving`（每次回到 `patrol` 都重头开始）。本例只有一层子状态，`Shallow` 和 `Deep` 表现一致；有两层以上嵌套时两者才有区别，参见 [三种历史模式对照](python_tutorial.md#回充后恢复巡检)。
- **进入与退出顺序**：离开 `checking` 去 `charging` 时，按“子 → 父”退出（先 `checking::onExit`，再 `patrol::onExit`）；回到 `patrol` 时，按“父 → 子”进入（先 `patrol::onEnter`，再 `checking::onEnter`）。
- **`stop()` 与 `reset()` 的区别**：`stop()` 会记录当前复合状态的历史，下次 `start()` 仍可按历史恢复；如果希望彻底清空历史重新从默认初始子状态开始，请先调用 `sm->reset()` 再 `sm->start()`。
- **历史只保存状态路径**：航点序号、目标坐标等业务数据请存放在 [根黑板](core_api.md#blackboard) 或应用自己的存储里。

## 带参数、守卫与全局急停

真实项目里，通常还会同时用到三件高频能力：**给事件附带参数（`payload`）**、**按条件决定是否放行（守卫 `GuardFn`）**，以及**任何时刻都能立刻接管的全局急停（`addGlobalTransition`）**。

```cpp
#include <easy_sm/core/builder.hpp>
#include <iostream>
#include <memory>
#include <string>

// 演示事件参数、守卫条件与全局急停的配合用法
int main() {
  using namespace easy_sm::core;
  StateMachineOptions opts;
  opts.logger = std::make_shared<ConsoleLogger>(LogLevel::Info);  // 打开控制台日志

  StateMachineBuilder builder(opts);
  builder
      .addLambdaState("idle", nullptr)
      .addLambdaState("moving", [](LambdaState& state) {
        state.onEnter([](StateContext& ctx) {
          // 事件附带的参数放在 triggerEvent()->payload 中，不会自动写入根黑板
          const Event* ev = ctx.triggerEvent();
          const std::string target =
              (ev && ev->payload) ? ev->payload->getOr<std::string>("target", "默认点")
                                  : "默认点";
          ctx.blackboard().set<std::string>("current_target", target);
          ctx.logger().info("出发前往: " + target);
        });
      })
      .addLambdaState("estop", nullptr)
      .setInitialState("idle")
      .addTransition(
          "idle", "go", "moving",
          // 守卫：电量大于 20 才允许出发，只做快速只读检查
          [](const StateContext& ctx, const Event&) {
            return ctx.blackboard().getOr<double>("battery", 100.0) > 20.0;
          })
      // 全局规则本身无条件先于普通状态规则匹配；priority=100 仅用于在多条全局规则之间排序
      .addGlobalTransition("ev.estop", "estop", nullptr, nullptr, 100);

  auto sm = builder.build();
  if (!sm || sm->start() != ErrorCode::Ok) return 1;

  // 1. 电量不足时，守卫拦截，停留在 idle
  sm->blackboard()->set<double>("battery", 15.0);
  auto payload = Blackboard::createRoot();
  payload->set<std::string>("target", "A点");
  sm->postEvent(Event::make("go", EventPriority::Normal, "app", payload));
  sm->processEvents();
  std::cout << "低电量出发后: " << sm->currentState() << '\n';

  // 2. 电量充足后重新发送，守卫放行并读取参数
  sm->blackboard()->set<double>("battery", 90.0);
  sm->postEvent(Event::make("go", EventPriority::Normal, "app", payload));
  sm->processEvents();
  std::cout << "满电出发后: " << sm->currentState() << '\n';

  // 3. 发送 Critical 级急停事件，全局规则立即接管
  sm->postEvent("ev.estop", EventPriority::Critical);
  sm->processEvents();
  std::cout << "急停后: " << sm->currentState() << '\n';
  return sm->stop() == ErrorCode::Ok ? 0 : 1;
}
```

运行输出：

```text
低电量出发后: idle
[INFO] 出发前往: A点
满电出发后: moving
急停后: estop
```

> 当单个状态的逻辑变复杂（需要多个成员变量，或者需要覆写 `isPreemptable`、`onPreemptRequested`、`onPreemptUpdate` 来支持优雅刹车/收尾）时，直接继承 [`StateBase`](core_api.md#state) 写独立状态类，再用 `builder.addState(std::make_shared<MyState>("moving"))` 注册即可，范例见 [扩展开发指南](extension_guide.md)。

## 接到已有事件循环

- **主线程周期运行**：在固定周期循环中调用 `tick()`，其他工作线程只调用 `postEvent()` 投递事件。如果后台线程耗时较长、可能等不到结果就被切走，进入状态时记住 `ctx.epoch()`，异步返回时用 [`postEventIfCurrent`](how_to.md#隔离旧任务的结果) 过滤过期结果。
- **纯事件驱动（不想空转）**：用 `setWakeupCallback` 唤醒工作线程，在工作线程里循环调用 `processEvents()` 排空当前队列（默认单次最多取 64 条；若回调可能持续自投事件，生产代码请加单轮次数上限或检查退出标志，避免消费循环不退出）。唤醒函数只做轻量的条件变量通知，不要在里面直接递归驱动；停机前先调用 `setWakeupCallback(nullptr)` 再退出线程。
- **上层直接切到另一个任务**：用 [`switchTaskAsync`](core_api.md#任务切换与回执) 提交切换并拿到 `std::future<ErrorCode>`。**不要**在唯一的驱动线程里刚提交就调 `future.get()` 死等——应继续推进 `tick()`，每次用 `future.wait_for(std::chrono::seconds(0))` 非阻塞检查就绪后再 `get()`。

接着可以继续阅读 [常见任务与排错](how_to.md) 或 [状态查询与图导出](core_api.md#状态查询与导出)。
