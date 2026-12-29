# Easy-statemachine

> [English](README.md) | **简体中文**

面向机器人多任务切换与复杂行为编排的 C++ 分层状态机库（Hierarchical State Machine, HSM），提供 **零 ROS 依赖的纯 C++14 核心引擎** 与 **可组合的 ROS 2 Jazzy 适配层**，适用于自动驾驶、移动导航、机械臂调度与多任务自主系统的生产环境部署。

## Python 快速开始

第一次使用可以跟着 [Python 分层状态机实战教程](docs/python_tutorial.md) 运行七个小程序，从发送第一个事件学到后台动作重试和离线回放。

使用 CPython 3.10 及以上版本，运行 `python -m pip install --upgrade easy-statemachine` 从 PyPI 安装。匹配平台的 wheel 已包含核心，无需安装 ROS 或自行链接 C++ 库。也可以在仓库根目录运行 `python -m pip install .` 从源码构建，需要 C++14 编译器。

```python
from easy_sm import Machine

sm = Machine("idle", {"idle": {"go": "moving"}})
sm.on("moving", "stop", "idle")

@sm.enter("moving")
def move(ctx):
    print(ctx.params["target"])

sm.send("go", target="A点")
assert sm.state == "moving"
```

字典、`on()` 和装饰器可以混用。已有仓库源码时，可在根目录运行 `python easy_sm_python/examples/resume_patrol.py` 对比三种历史模式。完整参数见 [Python 接口与打包说明](docs/python_api.md)。

Python 0.2.0 新增条件转移、异步动作、超时重试、实时观测、JSON Lines 回放和任务选择。运行 `python easy_sm_python/examples/mission.py` 可以看到[巡检任务](docs/python_tutorial.md#按剩余时间选择巡检任务)如何在预算内选目标，丢帧后重试并核对结果。

---

## 核心特性

- **分层状态机（HSM）与精确 LCA 转移语义**
  - 基于扁平状态哈希表与活跃帧栈 `ActiveFrame` 实现任意深度嵌套复合状态
  - 严格区分 `External`、`Internal`、`Local` 三种转移语义，支持 `None`、`Shallow`、`Deep` 历史恢复（含活跃态实时子路径恢复）
  - 支持全局通配转移规则（`from == "*"`）无条件优先匹配与活跃栈自底向上事件冒泡
- **Run-to-Completion 串行调度与双驱动模型**
  - 支持固定周期混合驱动（`tick()`）与纯事件驱动（`processEvents()` + `WakeupCallback`）
  - 内置 4 级优先级有界队列（`Low` / `Normal` / `High` / `Critical`），同优先级严格 FIFO；满队时 `Critical` 急停事件可挤出低优先级普通事件，确保急停指令永不丢弃
  - 集成 `LifecycleStepGuard` 重入保护，状态回调内安全触发 `postEvent`、`stop` 与 `reset`
- **两阶段协作式抢占与执行世代隔离**
  - 支持 `RejectIfBusy`、`Graceful`、`ForceImmediate` 三种任务切换策略，配合 `CancelToken` 线程安全取消信号与 `PreemptAck::AsyncCleanup` 非阻塞异步收尾及 `preempt_timeout` 兜底
  - 全局单调递增 `ExecutionEpoch` 在 `postEventIfCurrent` 入队与出队前执行双重核验，彻底隔离过期异步回调串扰
  - 提供 `switchTaskAsync` 返回 `std::future<ErrorCode>` 同步/异步回执，保证在停止、重置、挤出或强切下永不抛出 `broken_promise`
- **C++14 纯净核心与作用域黑板**
  - `easy_sm_core` 严格遵循 `cxx_std_14`，零 ROS 依赖，支持独立 CMake 集成
  - `Blackboard` 提供 C++14 类型安全存储、父子作用域遮蔽链、变更订阅与自定义调试序列化器
  - 完整钩子与可视化体系：`IStateMachineObserver`、`ITransitionInterceptor`、`TaskRegistry`、`IConfigLoader` 与 `MermaidExporter` / `DotExporter`
- **非侵入式 ROS 2 Jazzy 组合式集成**
  - `easy_sm_ros` 通过 `RosNodeInterfaces` 统一兼容普通 `rclcpp::Node` 与 `rclcpp_lifecycle::LifecycleNode`
  - 提供 `RosClock`（支持 `use_sim_time` 与单调高水位防倒退）、`RosLogger`、`RosActionState<ActionT>`、`RosServiceState<SrvT>`、`RosStateMachineBridge` 与开箱即用的 `sm_node`

---

## 分层架构

```mermaid
flowchart TB
    EX["easy_sm_examples<br/>(C++17 / ROS 2 Jazzy + nav2_msgs 巡检与抢占示例)"]
    ROS["easy_sm_ros<br/>(C++14 风格 API / ROS 2 Jazzy C++17 组合式适配层)"]
    MSGS["easy_sm_msgs<br/>(纯 ROS 2 IDL 接口包: 4 msg / 4 srv / 1 action)"]
    CORE["easy_sm_core<br/>(纯 C++14 状态机核心引擎 / 零 ROS 依赖)"]

    EX --> ROS
    EX --> MSGS
    EX --> CORE
    ROS --> MSGS
    ROS --> CORE
```

- **`easy_sm_core`**：零 ROS 依赖的纯 C++14 静态/共享库（CMake target: `easy_sm_core::easy_sm_core`），负责 HSM 引擎、优先级队列、两阶段抢占、黑板、建造者与图导出。
- **`easy_sm_msgs`**：纯 ROS 2 IDL 接口定义包（零 C++ 实现代码），定义状态观测、事件投递、任务切换与动作执行标准接口。
- **`easy_sm_ros`**：组合式 ROS 2 适配层（CMake target: `easy_sm_ros::easy_sm_ros` 与独立可执行文件 `sm_node`），桥接时钟、日志、Action/Service 异步状态、`CallbackGroup` 隔离与 `LifecycleNode` 生命周期映射。
- **`easy_sm_examples`**：生产级示范包，演示 `patrol` / `charging` / `estop` 三层深历史状态机以及基于 `RosActionState<nav2_msgs::action::NavigateToPose>` 的 Nav2 导航集成与本地自检。

---

## 仓库目录结构

```text
Easy-statemachine/
├── AGENT.md                        # 代码命名与中文注释规范
├── PROJECT.md                      # 架构、包边界与接口契约总纲
├── README.md                       # 项目总览与快速开始指南（English）
├── README_zh.md                    # 项目总览与快速开始指南（简体中文）
├── pyproject.toml                  # Python 包的构建与发行配置
├── easy_sm_python/                 # 原生绑定、Python 接口、示例与测试
├── docs/                           # 设计与接口文档目录
│   ├── architecture.md             # 系统架构、HSM/LCA、RTC 并发与抢占协议设计
│   ├── core_api.md                 # easy_sm_core 纯 C++14 公共 API 规范
│   ├── python_tutorial.md          # Python 实战教程与可运行案例
│   ├── python_api.md               # Python 安装、状态图、回调与发布流程
│   ├── ros2_interface.md           # easy_sm_msgs IDL 与 easy_sm_ros 集成规范
│   └── extension_guide.md          # 任务开发、扩展接口、示例运行与编码规范指南
├── easy_sm_core/                   # 纯 C++14 状态机核心引擎包
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── cmake/
│   ├── examples/standalone/        # 可单独编译的普通 C++ 程序
│   ├── include/easy_sm/core/       # 15 个公开 C++14 头文件
│   ├── src/                        # 11 个核心实现源文件
│   └── test/                       # GTest 单元测试套件
├── easy_sm_msgs/                   # 纯 ROS 2 IDL 接口包
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── msg/                        # KeyValue, StateInfo, TransitionEvent, StateMachineStatus
│   ├── srv/                        # PostEvent, SwitchTask, GetStatus, ListStates
│   └── action/                     # ExecuteTask
├── easy_sm_ros/                    # ROS 2 组合式适配层包
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── include/easy_sm_ros/        # 8 个适配层公开头文件
│   ├── src/                        # 桥接器、时钟、日志与 sm_node 实现
│   └── test/                       # test_ros_adapters, test_ros_action_service, test_ros_bridge
├── easy_sm_examples/               # Nav2 巡检/充电/急停示例包
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── include/easy_sm_examples/
│   ├── launch/                     # patrol_demo.launch.py
│   ├── src/                        # patrol_self_check, patrol_demo_node, nav2_stub_server_node
│   └── test/
└── tests_e2e/                      # 端到端审计与回归测试套件（含 COLCON_IGNORE）
```

---

## 文档索引

| 文档 | 内容说明 |
|---|---|
| [系统架构设计](docs/architecture.md) | 4 包分层边界、HSM/LCA 转移与历史语义、RTC 并发锁模型、有界优先级队列与两阶段协作抢占协议 |
| [Core API 参考](docs/core_api.md) | `easy_sm_core` 全部 15 个 `<easy_sm/core/*.hpp>` 头文件的 C++14 完整类型、方法签名与线程安全契约 |
| [Python 实战教程](docs/python_tutorial.md) | 用七个独立示例学习事件驱动、回充恢复、异步动作与离线回放 |
| [Python 接口](docs/python_api.md) | 通过 pip 安装、三种写法、分层状态与历史、生命周期及事件参数 |
| [ROS 2 接口与集成设计](docs/ros2_interface.md) | `easy_sm_msgs` 全部 `.msg`/`.srv`/`.action` IDL 契约、`RosNodeInterfaces`、`RosActionState`/`RosServiceState`、`RosStateMachineBridge` 与 `sm_node` |
| [扩展开发与实战指南](docs/extension_guide.md) | 任务范式选择、黑板作用域实践、异步回调防串扰、Nav2 示例剖析、扩展点接入与 `AGENT.md` 规范 |

---

## 构建与测试

### 1. 在普通 C++ 项目中使用 `easy_sm_core`

只需 CMake 3.16 及以上版本、支持 C++14 的编译器和系统线程库。无需安装 ROS、colcon 或 GTest。先从仓库根目录构建[独立示例](easy_sm_core/examples/standalone/main.cpp)。

```sh
cmake -S easy_sm_core/examples/standalone -B build/demo -DCMAKE_BUILD_TYPE=Release
cmake --build build/demo --config Release
```

运行 `./build/demo/easy_sm_demo`，使用 Visual Studio 生成器时运行 `.\build\demo\Release\easy_sm_demo.exe`。预期输出为 `idle -> running`。`postEvent()` 负责入队，示例随后调用 `processEvents()` 执行转移。需要周期更新、超时判断或异步清理时，在主循环中定期调用 `tick()`。

**直接引入源码**。假设已将核心库放到应用的 `third_party/easy_sm_core`，在应用的 `CMakeLists.txt` 中加入以下配置。

```cmake
add_subdirectory(third_party/easy_sm_core EXCLUDE_FROM_ALL)
add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE easy_sm_core::easy_sm_core)
```

**使用已安装的库**。从本仓库根目录构建并安装核心库，在应用中把上面的 `add_subdirectory(...)` 换成 `find_package(easy_sm_core CONFIG REQUIRED)`。配置应用时把 `CMAKE_PREFIX_PATH` 指向安装前缀。

```sh
cmake -S easy_sm_core -B build/core -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --config Release
cmake --install build/core --config Release --prefix "$PWD/install/easy_sm_core"
```

在 `main.cpp` 中包含 `<easy_sm/core/builder.hpp>`。两种接入方式都由 CMake 目标传递头文件路径、最低 C++ 标准和线程依赖。[Core API 接入指南](docs/core_api.md#普通-c-项目接入)提供完整的外部项目配置、手动链接命令和常见错误排查方法。

**运行核心单元测试**时需安装 GTest。下列命令适用于 Bash 和 PowerShell。

```sh
cmake -S easy_sm_core -B build/core-tests -DBUILD_TESTING=ON
cmake --build build/core-tests --config Release
cd build/core-tests
ctest -C Release --output-on-failure
cd ../..
```

### 2. 全量 ROS 2 Jazzy 构建与测试

在仓库根目录下执行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_CXX_FLAGS="-Wall -Wextra -Wpedantic -Werror"
source install/setup.bash
ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST colcon test
colcon test-result --all --verbose
```

---

## 快速运行示例（`easy_sm_examples` & `sm_node`）

完成上述 `colcon build` 并 `source install/setup.bash` 后，可以直接运行以下组件：

1. **非交互式全链路自检（内置本地 Nav2 桩服务，自动校验反馈、Deep History、Abort 恢复、服务端缺失与 `Critical` 急停）**：

```bash
ros2 run easy_sm_examples patrol_self_check
```

2. **通过 Launch 启动独立 Nav2 桩服务端与巡检演示节点**：

```bash
ros2 launch easy_sm_examples patrol_demo.launch.py
```

3. **分别在两个终端运行桩服务端与巡检节点**：

```bash
# 终端 1：启动 Nav2 NavigateToPose 本地桩服务端
ros2 run easy_sm_examples nav2_stub_server_node

# 终端 2：启动巡检演示节点（禁用内置桩，对接外部服务端）
ros2 run easy_sm_examples patrol_demo_node --ros-args -p use_nav2_stub:=false
```

4. **运行开箱即用的通用演示状态机节点 `sm_node`**：

```bash
ros2 run easy_sm_ros sm_node
```

可通过 ROS 2 CLI 实时观测状态机并交互控制：

```bash
ros2 topic echo /patrol_demo_node/status
ros2 topic echo /patrol_demo_node/transitions
ros2 service call /patrol_demo_node/list_states easy_sm_msgs/srv/ListStates "{graph_format: 'mermaid'}"
ros2 service call /patrol_demo_node/switch_task easy_sm_msgs/srv/SwitchTask "{target_state: 'charging', preempt_policy: 1, params: [], reason: 'low_battery'}"
```
