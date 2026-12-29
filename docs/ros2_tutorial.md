# ROS 2 入门教程

[文档首页](index.md) · [核心概念](concepts.md) · [接口速查](ros2_interface.md#端点速查) · [节点参数](ros2_interface.md#smnode)

本教程带你把状态机跑在 ROS 2 Jazzy 上：先用自带的通用节点 `sm_node` 体验**投递事件**、**直接切任务**和**用 Action 跟踪执行**，再把状态机挂到你自己的 `rclcpp::Node`，最后跑一遍带本地模拟 Nav2 的完整[模拟巡检](#模拟巡检)。

## 先搞懂：ROS 2 里三种外部控制方式怎么选？

挂载了 `RosStateMachineBridge` 后，外部节点或命令行有三种方式控制状态机，别混用：

| 想要的结果 | 使用的接口 | 生活中的比喻 | 如何确认结果 |
|---|---|---|---|
| **按状态图流程发事件** | [PostEvent](ros2_interface.md#postevent)（服务） | 往信箱投一封信 | 响应 `accepted=true` **只代表成功入队**，随后通过 `~/status` 或 `~/transitions` 确认状态是否真的切过去 |
| **调度器直接点名切状态** | [SwitchTask](ros2_interface.md#switchtask)（服务） | 电话通知主管立刻换班 | 服务响应直接返回**最终切换结果**以及收到请求时的 `previous_state`（但不等目标任务干完） |
| **派发任务并一直盯到干完** | [ExecuteTask](ros2_interface.md#executetask)（动作） | 下达一张带进度条的工单 | 持续收到进度反馈，直到目标状态经 `onDone` 正常退出（`SUCCEEDED`）、失败/超时/被抢占退出（`ABORTED`）或被取消（`CANCELED`） |

## 准备环境

以下命令使用 Linux、Bash 和 ROS 2 Jazzy。准备 C++17 编译器、CMake、`colcon` 以及已初始化并更新过的 `rosdep`。先进入克隆后的仓库根目录，应当能看到 `easy_sm_core`、`easy_sm_msgs`、`easy_sm_ros` 和 `easy_sm_examples`。Python 的 pip 包不包含这些 ROS 节点。

本文用两个终端。**在每个终端中**从仓库根目录执行下面的环境设置。示例只在本机发现节点，两个终端使用同一个空闲的 ROS 域。若本机已使用域 `84`，请在各终端改用相同的其他空闲域。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=84
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

## 构建与启动

**终端一**安装依赖并构建通用节点。第一条命令可能需要系统软件包管理权限。`--packages-up-to easy_sm_ros` 会同时构建核心与消息包，跳过依赖 `nav2_msgs` 的巡检示例。

```bash
rosdep install --from-paths easy_sm_core easy_sm_msgs easy_sm_ros --ignore-src -y
colcon build --packages-up-to easy_sm_ros
source install/setup.bash
ros2 run easy_sm_ros sm_node
```

看到 `SmNode entered state: idle` 后，在这个终端保持节点运行。

> **为什么命令叫 `sm_node`，接口却叫 `/easy_sm_node/...`？**
> `sm_node` 是**可执行文件名**，它启动后的默认 **ROS 节点名是 `/easy_sm_node`**。桥接器默认使用私有前缀 `~/`，ROS 2 会把 `~/` 自动展开成当前节点名，所以 `~/get_status` 就变成了 `/easy_sm_node/get_status`。

**终端二**完成[环境设置](#准备环境)后，加载刚构建好的工作区并查询状态。

```bash
source install/setup.bash
ros2 node info /easy_sm_node
ros2 service call /easy_sm_node/get_status easy_sm_msgs/srv/GetStatus \
  "{include_blackboard: false}"
```

在响应里找到 `status.running` 和 `status.state.leaf_state`，预期分别为 `true` 和 `idle`。`status.available_events` 中应能看到 `ev.start` 和 `ev.estop`（表示当前状态下可响应的候选事件）。想查看整个状态图时，调用 [ListStates](ros2_interface.md#liststates)：

```bash
ros2 service call /easy_sm_node/list_states easy_sm_msgs/srv/ListStates \
  "{graph_format: 'mermaid'}"
```

`states` 包含 `idle`、`working`、`charging`、`estop`。将 `graph_text` 的内容交给 Mermaid 渲染，或改用 `graph_format: 'dot'` 获取 Graphviz 文本。

## 投递事件

在终端二发送开始事件，再读取一条状态快照。

```bash
ros2 service call /easy_sm_node/post_event easy_sm_msgs/srv/PostEvent \
  "{event_id: 'ev.start', priority: 1, params: []}"
ros2 topic echo /easy_sm_node/status --once
```

### 看懂 `PostEvent` 里的几个关键字段

- **`priority` 一定要显式填！** 如果不写，ROS 2 会按 `uint8` 默认值填 `0`（低优先级）。四个取值含义如下：
  - `0` = `Low`（低优先级）
  - `1` = `Normal`（**普通事件推荐值**）
  - `2` = `High`（高优先级，先于普通事件出队）
  - `3` = `Critical`（紧急优先级，如急停 `ev.estop`；队列满时可挤掉较低优先级事件）
- **`params` 怎么传参数？** 每个条目都是 `{key: '...', value: '...', type_hint: '...'}`，`value` 一律写字符串，`type_hint` 支持 `''`/`'string'`、`'bool'`、`'int'`、`'int64'`、`'double'`。注意：这些参数放在触发事件的 `payload` 中（C++ 状态里通过 `ctx.triggerEvent()->payload` 读取），**不会自动写入全局根黑板**。
- **`accepted=true` + `error_code=0` 代表什么？** 只说明事件已经放进状态机队列。节点默认每秒自动驱动 20 次（约 50 ms 一轮），处理后终端一会记录进入 `working`，下一次状态快照会出现：

```yaml
running: true
state:
  leaf_state: working
  active_path: [root, working]
```

> **为什么两个监控话题行为不一样？**
>
> - `~/status` 使用 `transient_local`（锁存）QoS：哪怕你**晚订阅**，也能拿到最近一次状态快照（想确保立即拿到锁存消息，可加 `--qos-durability transient_local`）。如果刚发完 `post_event` 立刻 `echo` 读到旧快照，等下一次更新后再查一次 [GetStatus](ros2_interface.md#getstatus) 即可。
> - `~/transitions` 使用 `volatile`（实时流水）QoS：只推送**订阅之后**新发生的转移和被拒记录，不会回放历史；完全没有匹配规则的事件也不会产生记录。

试着再次发送相同的 `ev.start`。它仍会返回 `accepted=true`（成功入队），但 `working` 没有这条转移，状态会保持不变。要实时看每一步跳变，可另开终端完成环境设置、加载 `install/setup.bash` 后运行 `ros2 topic echo /easy_sm_node/transitions`。

## 切换任务

当前处于 `working`。按图走本应发 `ev.charge`，这里改用 `SwitchTask` 直接点名切去 `charging`，体会一下它和 `PostEvent` 的区别：

```bash
ros2 service call /easy_sm_node/switch_task easy_sm_msgs/srv/SwitchTask \
  "{target_state: 'charging', preempt_policy: 1, params: [], reason: 'low_battery'}"
```

### 看懂 `preempt_policy` 的三种策略

`preempt_policy` 同样建议**显式填写**（ROS 请求默认是 `0`，而 C++ 代码默认是 `1`）：

- `0` = `RejectIfBusy`（**忙就拒绝**：如果当前状态正在异步收尾，或上次 `onUpdate` 返回 `Running`，直接拒绝切换）
- `1` = `Graceful`（**礼貌打断，日常推荐**：检查拦截器与是否可抢占，允许旧状态先安全刹车/取消导航再切）
- `2` = `ForceImmediate`（**立刻强切，紧急专用**：跳过拦截器、`isPreemptable()`、忙检查和异步等待，以最高优先级立刻接管）

预期响应为 `accepted=true`、`previous_state='working'`、`error_code=0`。与 `PostEvent` 不同，**收到 `SwitchTask` 的 `accepted=true` 时，状态机已经切到 `charging` 了**。接下来用充电完成事件回到 `idle`：

```bash
ros2 service call /easy_sm_node/post_event easy_sm_msgs/srv/PostEvent \
  "{event_id: 'ev.done', priority: 1, params: []}"
ros2 service call /easy_sm_node/get_status easy_sm_msgs/srv/GetStatus \
  "{include_blackboard: false}"
```

## 跟踪动作

先在通用节点上做一次**预期超时**的实验，直观理解 `ExecuteTask` 是怎么判断成功、失败和超时的。终端二发出目标并等待约两秒：

```bash
ros2 action send_goal /easy_sm_node/execute_task easy_sm_msgs/action/ExecuteTask \
  "{target_state: 'working', params: [], timeout_sec: 2.0}" --feedback
```

目标受理后，状态机以 `Graceful` 切入 `working`，客户端持续收到带 `current_state` 和 `progress` 的反馈。**这里为什么会超时中止？**

- `ExecuteTask` 只有观察到目标状态通过 **`onDone`（内置成功事件 `__sm.state.succeeded`）** 正常退出时，才会返回 `SUCCEEDED`。
- 通用演示节点 `sm_node` 的 `working` 状态只在进入时打了一条日志，没有返回 `UpdateResult::Succeeded` 的更新回调，因此 2 秒后触发动作超时，最终结果为 `ABORTED`、`success=false`、`error_code=12`（`Timeout`）。
- **两个常见误区**：
  1. `progress` 表示“已耗时 ÷ `timeout_sec`”（限制在 `0.0` 到 `0.99`，成功结束发 `1.0`；`timeout_sec=0` 时固定发 `0.5`），**不是**物理导航进度百分比。
  2. 动作超时只结束 Action 跟踪，**不会自动把状态机切出 `working`**，此时叶子状态仍是 `working`。如果希望客户端取消动作时自动回退到安全状态，可在 C++ 的 [BridgeOptions](ros2_interface.md#bridgeoptions) 里配置 `cancel_fallback_state`（例如 `"idle"`）。

下一节我们亲手写一个会自动返回成功的节点，看看 `SUCCEEDED` 的完整效果。到这里可以在终端一按 `Ctrl+C` 停止通用示例。

## 接入自己的节点

已有 `rclcpp::Node` 时，用 [RosStateMachineBridge](ros2_interface.md#rosstatemachinebridge) 把核心状态机挂上去，就能立刻拥有全部 7 个 ROS 2 端点和自动 20 Hz 定时器驱动。

下面的 `scan` 状态在第一次 `tick()` 时返回 `UpdateResult::Succeeded`，由 `onDone("scan", "idle")` 正常退出到 `idle`，因此 `ExecuteTask` 会收到 `SUCCEEDED`。

在已加载仓库 `install/setup.bash` 的终端一中，另建一个空的应用目录并进入，保存以下两个文件。若使用已有的 ament 包，也请在其 `package.xml` 声明 `rclcpp`、`easy_sm_core` 和 `easy_sm_ros` 依赖。

**CMakeLists.txt**

```cmake
cmake_minimum_required(VERSION 3.16)
project(task_host LANGUAGES C CXX)

find_package(rclcpp REQUIRED)
find_package(easy_sm_core CONFIG REQUIRED)
find_package(easy_sm_ros REQUIRED)

add_executable(task_host main.cpp)
target_compile_features(task_host PRIVATE cxx_std_17)
target_link_libraries(task_host PRIVATE
  rclcpp::rclcpp easy_sm_core::easy_sm_core easy_sm_ros::easy_sm_ros)
```

**main.cpp**

```cpp
#include <memory>
#include <utility>

#include "easy_sm/core/builder.hpp"
#include "easy_sm_ros/ros_bridge.hpp"
#include "rclcpp/rclcpp.hpp"

// 将一个可完成的扫描任务挂到普通 ROS 节点
int main(int argc, char** argv) {
  namespace core = easy_sm::core;
  namespace ros = easy_sm::ros;
  rclcpp::init(argc, argv);

  // 节点名决定默认端点前缀，状态机实例名用于状态快照
  auto node = std::make_shared<rclcpp::Node>("task_host");
  auto options = ros::RosStateMachineBridge::makeStateMachineOptions(
      ros::RosNodeInterfaces(node), "scanner");

  // 扫描状态在首次更新时报告成功
  core::StateMachineBuilder builder(options);
  builder.addLambdaState("idle", [](core::LambdaState&) {})
      .addLambdaState("scan", [](core::LambdaState& state) {
        state.onUpdate([](core::StateContext&, core::Duration) {
          return core::UpdateResult::Succeeded;
        });
      })
      .setInitialState("idle")
      .onDone("scan", "idle");

  // 先检查构建结果，再把状态机交给桥接器
  auto machine = builder.build();
  if (!machine) {
    rclcpp::shutdown();
    return 1;
  }
  ros::RosStateMachineBridge bridge(node, std::move(machine));
  if (bridge.start() != core::ErrorCode::Ok) {
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  bridge.stop();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
```

终端一在应用目录执行构建并运行。桥接器在 `spin` 期间保持存活，由定时器驱动状态机：

```bash
cmake -S . -B build
cmake --build build
./build/task_host
```

终端二仍使用仓库工作区的环境。这里的端点前缀来自节点名 `task_host`，状态快照的 `name` 则是 `scanner`：

```bash
ros2 action send_goal /task_host/execute_task easy_sm_msgs/action/ExecuteTask \
  "{target_state: 'scan', params: [], timeout_sec: 5.0}" --feedback
```

预期动作状态为 `SUCCEEDED`，结果中 `success=true`、`final_state='idle'`、`error_code=0`。结束时在终端一按 `Ctrl+C`。

### 进阶实战时记住这 3 件事

1. **真实项目推荐用 `MultiThreadedExecutor`**：上面极简示例用了单线程 `rclcpp::spin(node)`；一旦状态里对接了外部 Action/Service 或外部并发调服务，请换成 `rclcpp::executors::MultiThreadedExecutor`，才能让桥接器分好的定时器/服务/动作回调组互不阻塞。
2. **用 `LifecycleNode` 也能直接挂**：把 `rclcpp_lifecycle::LifecycleNode::SharedPtr` 传给 `RosStateMachineBridge` 后，默认自动绑定 5 个生命周期回调（`on_configure` 发快照、`on_activate` 启动、`on_deactivate` 停止、`on_cleanup` 重置、`on_shutdown` 停止）。注意：`LifecycleNode` 加入执行器要写 `executor.add_node(node->get_node_base_interface())`，且不要再手动调 `bridge.start()`——后续由 `ros2 lifecycle set` 触发 `configure → activate` 时自动启动。
3. **调外部 Nav2 等 Action / Service 别自己手写回调防串扰**：直接继承 [RosActionState](ros2_interface.md#rosactionstate)（自动处理服务端检查、目标取消、两阶段异步清理与 `epoch` 隔离）或 [RosServiceState](ros2_interface.md#rosservicestate)（自动处理非阻塞调用、超时清理挂起请求与 `epoch` 隔离，超时由 `onFail` 接住）。

## 模拟巡检

这里使用 `easy_sm_examples` 和本地模拟的 Nav2 `NavigateToPose` 服务端，无需连接底盘。请先停止前面的示例，使用新的终端一回到仓库根目录，完成[环境设置](#准备环境)。自检会先验证没有导航服务时的恢复流程，请在没有其他 `/navigate_to_pose` 服务端的域中运行。

```bash
rosdep install --from-paths easy_sm_core easy_sm_msgs easy_sm_ros easy_sm_examples --ignore-src -y
colcon build --packages-up-to easy_sm_examples
source install/setup.bash
ros2 run easy_sm_examples patrol_self_check
```

成功时日志包含 `[SelfCheck 6/6]`，进程退出码为 `0`。自检覆盖服务缺失、导航反馈、充电后恢复、协作取消、失败重试和急停事件。先前出现的模拟故障日志可以对照 [自检代码](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_examples/src/patrol_machine.cpp) 查看。

接下来仍在终端一启动持续运行的示例。让启动文件同时创建独立的桩服务端和巡检节点，并关闭自动巡检，便于先观察 `idle`：

```bash
ros2 launch easy_sm_examples patrol_demo.launch.py \
  auto_start_patrol:=false nav2_action_name:=demo_navigate_to_pose
```

**终端二**回到仓库根目录重新加载工作区。确认动作服务端已经出现，再开始巡检：

```bash
source install/setup.bash
ros2 action info /demo_navigate_to_pose
ros2 service call /patrol_demo_node/post_event easy_sm_msgs/srv/PostEvent \
  "{event_id: 'ev.start_patrol', priority: 1, params: []}"
ros2 topic echo /patrol_demo_node/status --once
```

`state.active_path` 中应出现 `operational` 和 `operational/patrol`。最后一个元素随任务在 `operational/patrol/moving` 和 `operational/patrol/inspecting` 之间切换。现在模拟低电量：

```bash
ros2 service call /patrol_demo_node/post_event easy_sm_msgs/srv/PostEvent \
  "{event_id: 'ev.low_battery', priority: 2, params: []}"
ros2 service call /patrol_demo_node/get_status easy_sm_msgs/srv/GetStatus \
  "{include_blackboard: true}"
```

正在导航时，协作取消可能需要几个调度周期（`moving` 会先异步取消 Nav2 目标，等取消完成后再切去 `charging`）。等待 `state.leaf_state` 变成 `charging`，黑板摘要中应有 `is_charging`。即使模拟电量已满，也要发送充电完成事件：

```bash
ros2 service call /patrol_demo_node/post_event easy_sm_msgs/srv/PostEvent \
  "{event_id: 'ev.charged', priority: 1, params: []}"
ros2 topic echo /patrol_demo_node/status --once
```

`operational` 使用深历史恢复上次活动的子路径。恢复到短暂的巡检状态后可能很快进入下一个航点，想看准确顺序请提前订阅 `/patrol_demo_node/transitions`。完成后在终端一按 `Ctrl+C` 结束启动文件。

还可以用 `ros2 run easy_sm_examples patrol_demo_node` 启动进程内的导航桩。若已有外部动作服务端，请单独运行该节点并传入 `--ros-args -p use_nav2_stub:=false -p auto_start_patrol:=false`，用 `nav2_action_name` 指定动作名。启动文件本身会创建桩服务端，请避免在同一动作名下重复启动。参见 [启动文件](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_examples/launch/patrol_demo.launch.py) 与 [巡检状态实现](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_examples/include/easy_sm_examples/patrol_states.hpp)。

## 常见问题

| 现象 | 建议检查 |
|---|---|
| `Package 'easy_sm_ros' not found` | 在当前终端从仓库根目录加载 `install/setup.bash`，用 `ros2 pkg executables easy_sm_ros` 查找 `sm_node` |
| `nav2_msgs` 找不到 | 为 `easy_sm_examples` 安装依赖，或只构建 `--packages-up-to easy_sm_ros` |
| 服务一直等待 | 比较两端的 `ROS_DOMAIN_ID`，执行 `ros2 node list` 和 `ros2 service list -t`，区分 `/easy_sm_node`、`/task_host` 与 `/patrol_demo_node` |
| 返回 `NotStarted` | 查看 `autostart` 及生命周期状态。`SmNode` 若关闭自启动，需要应用调用 `node->bridge().start()` |
| 返回 `InvalidArgument` | 用 `ros2 interface show easy_sm_msgs/srv/PostEvent` 检查字段。优先级仅为 `0` 至 `3`，`KeyValue.value` 要写成字符串 |
| 已入队，状态不变 | 核对 `available_events`、守卫和 `tick_rate_hz`。自动驱动频率为 `0.0` 时，外部程序需要自行驱动状态机 |
| 动作一直没有结果 | 确认目标能经 `onDone` 等终结规则退出。将 `timeout_sec` 设为正值可限制桥接器跟踪目标的时间，还需保证执行器能调度定时器 |
| 状态驻留时间不增长 | 检查 `use_sim_time` 与 `/clock`。桥接器定时器可以继续运行，核心的 ROS 时钟可能仍然暂停 |

各字段定义、默认参数和错误码见 [ROS 2 接口参考](ros2_interface.md)。要继续阅读状态树和抢占流程，可查看 [扩展指南](extension_guide.md)。
