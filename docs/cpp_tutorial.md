# C++ 入门教程

[文档首页](index.md) · [接口索引](api.md) · [C++ API](core_api.md) · [编译与链接排错](core_api.md#常见问题)

本教程从普通 C++ 应用开始，先让一个事件改变状态，再给任务添加周期更新和中断恢复。每段 `main.cpp` 都是一个独立程序。完成第一节后可以沿用同一份 `CMakeLists.txt`，逐次替换 `main.cpp` 并重新构建。

## 准备工程

准备 CMake 3.16 或更新版本、支持 C++14 的编译器和系统线程库。无需安装 ROS 2、Python 或 GTest。已经下载仓库的读者也可以先构建[独立示例](https://github.com/dmouD/Easy-statemachine/tree/main/easy_sm_core/examples/standalone)。

在自己的工程中，将仓库里的 `easy_sm_core` 整个目录放入 `third_party`，保留其中的 `cmake`、`include` 和 `src` 等子目录。

```text
my_app/
├── CMakeLists.txt
├── main.cpp
└── third_party/
    └── easy_sm_core/
        ├── CMakeLists.txt
        └── ...
```

把以下内容保存为 `my_app/CMakeLists.txt`。

```cmake
cmake_minimum_required(VERSION 3.16)
project(my_app LANGUAGES CXX)

add_subdirectory(third_party/easy_sm_core EXCLUDE_FROM_ALL)
add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE easy_sm_core::easy_sm_core)
```

`easy_sm_core::easy_sm_core` 会传递头文件目录、最低语言标准和线程库依赖。如果有多个项目共用一份库，请按[安装后复用](core_api.md#安装后在多个项目中复用)配置 `find_package`。

## 第一个程序

把以下代码保存为 `my_app/main.cpp`。先声明状态和规则，调用 `build()` 后再启动。C++ 应用需要显式启动状态机。

```cpp
#include <easy_sm/core/builder.hpp>
#include <iostream>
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

在 `my_app` 目录下执行以下命令。MSVC 用户可以使用 Visual Studio 开发者 PowerShell。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

| 生成器和平台 | 运行命令 |
|---|---|
| Linux 或 macOS 的 Makefiles、Ninja | `./build/my_app` |
| Windows 的 Ninja | `.\build\my_app.exe` |
| Visual Studio 多配置生成器 | `.\build\Release\my_app.exe` |

程序输出以下一行。

```text
idle -> running
```

第一处查询仍然读到 `idle`，因为 [`postEvent`](core_api.md#事件与驱动) 只把事件放进队列。第二处查询在 `processEvents()` 后执行，读到处理后的状态。把事件名换成 `"unknown"` 再试一次，会得到 `idle -> idle`。出队数量和实际发生的转移数量可以不同。

## 周期更新

常见的控制程序每隔一段时间调用一次 `tick()`。下面用两次更新模拟一个任务。第一次返回 `Running`，第二次返回 `Succeeded`，由 [`onDone`](core_api.md#statemachinebuilder) 规则把内置成功事件映射到 `done`。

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

再次运行 `cmake --build build --config Release`，然后执行程序。

```text
scan
done
```

如果只调用 `processEvents()`，这段程序会一直停留在 `scan`。`tick()` 会先处理队列，再检查超时、执行更新，然后再处理一批事件。实际项目里应让更新函数快速返回，耗时的设备操作交给工作线程。对需要超时和失败分支的任务，可以配置 [`StateConfig::timeout`](core_api.md#时间配置)、`onTimeout` 和 `onFail`。

## 恢复巡检

`patrol` 有 `moving` 和 `checking` 两个子状态。把 `low` 写在父状态上，两个子状态就能共享回充逻辑。C++ 的状态标识在整台机器中唯一，父子关系由 `addLambdaState` 的第三个参数指定。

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

替换 `main.cpp` 后重新构建并运行，最后一行应为 `checking`。

```text
moving
checking
charging
checking
```

将 `Deep` 改为 `None`，最后一行会变成 `moving`。本例中巡检只有一层子状态，`Shallow` 和 `Deep` 的结果相同。多一层检查工序时，两者才会显示差别，见[三种历史模式对照](python_tutorial.md#回充后恢复巡检)。

历史保存的是状态路径。恢复具体工单、航点序号等业务数据时，请把它们保存在[根黑板](core_api.md#blackboard)或应用自己的存储里。

## 接到已有事件循环

- **主线程周期运行**。在固定周期中调用 `tick()`，其他线程只投递事件。若需要等到后台结果，再用 [`postEventIfCurrent`](how_to.md#隔离旧任务的结果) 过滤上一次任务的晚到结果。
- **应用只响应外部事件**。用 `setWakeupCallback` 通知应用线程处理队列。`processEvents()` 默认最多取出 64 条，达到上限时可以再安排一次处理。唤醒函数只负责通知，避免在里面递归驱动。
- **直接切到另一个任务**。用 [`switchTaskAsync`](core_api.md#任务切换与回执) 获取回执。驱动线程继续调用 `tick()`，确认回执已就绪后再读取结果。不要让唯一的驱动线程阻塞在 `get()` 上。

接着可以试试[根据黑板读数决定转移](core_api.md#守卫与动作)，或查阅[状态查询与图导出](core_api.md#状态查询与导出)。
