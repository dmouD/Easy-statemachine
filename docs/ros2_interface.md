# ROS 2 接口参考

[文档首页](index.md) · [核心概念](concepts.md) · [ROS 2 入门教程](ros2_tutorial.md) · [核心接口](core_api.md) · [系统架构](architecture.md)

`easy_sm_msgs` 用 `rosidl_default_generators` 定义 4 个消息、4 个服务和 1 个动作，引用 `builtin_interfaces` 和 `action_msgs`。`easy_sm_ros` 在 ROS 2 Jazzy 中提供 C++17 适配器，命名空间为 `easy_sm::ros`，导出的 CMake 目标为 `easy_sm_ros::easy_sm_ros`。纯 C++14 核心可以独立使用。

## 端点速查

默认前缀 `~/` 表示节点私有命名空间。运行 `ros2 run easy_sm_ros sm_node` 时将 `~` 换成 `/easy_sm_node`。巡检示例使用 `/patrol_demo_node`。自定义节点名和命名空间会改变实际路径。

> **一分钟分清这 7 个端点怎么配合**：
>
> - **看状态**：订阅 `~/status`（锁存最新快照），或调用 `~/get_status`（还能顺便看根黑板键值）；
> - **看流水与画图**：订阅 `~/transitions` 看实时跳变和拒绝原因，调用 `~/list_states` 导出 Mermaid / DOT 状态图；
> - **下发控制**：按状态图发事件调 `~/post_event`（只确认入队）；直接点名切状态调 `~/switch_task`（等切换结算）；派发任务并一直盯到干完用 `~/execute_task`（Action）。

| 端点 | 接口类型 | 用途与默认配置 |
|---|---|---|
| `~/status` | [easy_sm_msgs/msg/StateMachineStatus](#statemachinestatus) | 最新状态，可靠、`transient_local`，保留 1 条 |
| `~/transitions` | [easy_sm_msgs/msg/TransitionEvent](#transitionevent) | 接受及拒绝的转移，可靠、`volatile`，保留最近 64 条 |
| `~/post_event` | [easy_sm_msgs/srv/PostEvent](#postevent) | 返回事件入队结果 |
| `~/switch_task` | [easy_sm_msgs/srv/SwitchTask](#switchtask) | 返回直接切换的结果 |
| `~/get_status` | [easy_sm_msgs/srv/GetStatus](#getstatus) | 按需查询状态和根黑板摘要 |
| `~/list_states` | [easy_sm_msgs/srv/ListStates](#liststates) | 返回状态列表和 Mermaid 或 DOT 图 |
| `~/execute_task` | [easy_sm_msgs/action/ExecuteTask](#executetask) | 切换、跟踪目标、反馈和终结结果 |

- 字段与返回值见 [KeyValue](#keyvalue)、[StateInfo](#stateinfo) 和[错误码](#错误码)。
- 节点与配置见 [SmNode](#smnode)、[RosStateMachineBridge](#rosstatemachinebridge)、[BridgeOptions](#bridgeoptions) 和 [LifecycleNode](#lifecyclenode)。
- 适配器见 [RosNodeInterfaces](#rosnodeinterfaces)、[RosClock](#rosclock)、[RosLogger](#roslogger)、[RosStateBase](#rosstatebase)、[RosActionState](#rosactionstate) 和 [RosServiceState](#rosservicestate)。

在加载了工作区的终端中，可以用 `ros2 interface show easy_sm_msgs/srv/PostEvent` 等命令检查本机安装的接口。以下定义以 `---` 分隔服务的请求与响应，或动作的目标、结果与反馈。

## 消息

### KeyValue

[easy_sm_msgs/msg/KeyValue.msg](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_msgs/msg/KeyValue.msg)

```text
string key        # 参数或黑板键名
string value      # 字符串化后的参数或黑板值
string type_hint  # 可选类型提示（如 bool、int、int64、double、string）
```

服务和动作通过 `KeyValue[] params` 传参。新手记住两条规则即可：① `key` 必须非空，**`value` 哪怕是数字或布尔也始终写成字符串**（如 `'3'`、`'true'`），由 `type_hint` 决定写入事件载荷黑板时的 C++ 类型；② 这些参数随触发事件传递（在 `ctx.triggerEvent()->payload` 中读取），**不会自动写进全局根黑板**。

| `type_hint` | 写入类型 | 合法输入示例或约束 |
|---|---|---|
| 空字符串、`string` | `std::string` | `'A点'` |
| `bool` | `bool` | `'true'`、`'false'`、`'1'`、`'0'` |
| `int` | `int` | 十进制，范围为 `INT_MIN` 至 `INT_MAX` |
| `int64` | `std::int64_t` | 有符号 64 位十进制整数 |
| `double` | `double` | `'0.35'` 等有效有限数值，拒绝 `NaN` 和无穷大 |

以下请求使用 [PostEvent](#postevent) 传递航点编号。

```yaml
event_id: ev.start
priority: 1
params:
  - key: waypoint
    value: '3'
    type_hint: int
```

核心状态可以经 `ctx.triggerEvent()` 读取触发事件。访问 `payload` 前先检查事件和载荷是否为空。参数不会自动并入根黑板，需跨状态保留的值应由业务代码显式写入。

[ros_bridge.hpp](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_ros/include/easy_sm_ros/ros_bridge.hpp) 提供两个转换函数。

- `bool applyKeyValuesToBlackboard(const std::vector<easy_sm_msgs::msg::KeyValue>& key_values, easy_sm::core::Blackboard& blackboard, std::string* error_message = nullptr)` 先解析全部条目。格式校验失败时返回 `false`，可从 `error_message` 读取原因。通过后按输入顺序逐项写入，重复键以后次为准。多次写入之间没有事务隔离。
- `std::vector<easy_sm_msgs::msg::KeyValue> blackboardToKeyValues(const easy_sm::core::Blackboard& blackboard)` 调用 `dumpSummary(true)`，按键名排序并将 `type_hint` 统一设为 `"string"`。摘要适合调试，不能据此还原原始类型。

### StateInfo

[easy_sm_msgs/msg/StateInfo.msg](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_msgs/msg/StateInfo.msg)

```text
string leaf_state          # 当前所处的叶子状态标识
string[] active_path       # 从根到当前叶子的活跃状态路径列表
float64 time_in_state_sec  # 在当前状态中的累计驻留时间（秒，桥接器钳位 >= 0.0）
bool is_preempting         # 是否正处于异步抢占清理阶段
```

`leaf_state` 是最深的活跃状态标识。`active_path` 从隐式根状态 `root` 排列到叶子状态，停机后为空。`time_in_state_sec` 以秒表示叶子状态的驻留时间，下限为零。看到 `is_preempting=true` 时，旧任务可能正在异步清理。

### StateMachineStatus

`~/status` · [easy_sm_msgs/msg/StateMachineStatus.msg](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_msgs/msg/StateMachineStatus.msg)

```text
string name                 # 状态机实例名称
bool running                # 状态机当前是否处于运行状态
StateInfo state             # 当前活跃状态详细信息快照
string[] available_events   # 当前活跃状态链及全局规则可响应的事件列表
```

`~/status` 发布此消息，[GetStatus](#getstatus) 也返回相同结构。`name` 来自核心实例。`available_events` 列出活跃路径和全局规则的候选事件，查询时不运行守卫。当前有候选规则的事件仍可能在处理时被拒绝。

桥接器在初始化、启动、停机、重置、接受转移以及周期定时器触发时发布快照。核心先发转移通知，再进入目标路径并更新快照。自动 `tick()` 完成时若叶子发生了变化，桥接器会再发布一次。要检查结果，请等待预期的叶子状态或稍后调用 `get_status`。希望订阅时读取最近一次快照，可使用 `ros2 topic echo /easy_sm_node/status --qos-durability transient_local --once`。

### TransitionEvent

`~/transitions` · [easy_sm_msgs/msg/TransitionEvent.msg](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_msgs/msg/TransitionEvent.msg)

```text
builtin_interfaces/Time stamp  # 转移或拒绝事件发生的时间戳
string from_state              # 源叶子状态标识
string to_state                # 目标叶子状态标识
string event_id                # 触发本次转移的事件标识
string reason                  # 状态转移说明或被拒绝原因
bool accepted                  # 本次状态转移是否被接受执行
```

`~/transitions` 记录内部转移、跨状态转移以及守卫、拦截器等导致的拒绝。`accepted` 表示引擎对这次转移的决定，区别于 [PostEvent](#postevent) 的入队回执。内部转移的源和目标可能相同，拒绝记录中的 `to_state` 可能为空。完全没有匹配规则的事件不会生成记录。此话题不会为新订阅者重放此前的转移。

## 服务

### PostEvent

`~/post_event` · [easy_sm_msgs/srv/PostEvent.srv](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_msgs/srv/PostEvent.srv)

```text
uint8 PRIORITY_LOW=0
uint8 PRIORITY_NORMAL=1
uint8 PRIORITY_HIGH=2
uint8 PRIORITY_CRITICAL=3

string event_id
uint8 priority
KeyValue[] params
---
bool accepted
int32 error_code
string message
```

将事件交给 `StateMachine::postEvent`，由后续调度选择匹配的规则。`accepted=true` 仅表示入队成功。请显式填写优先级，普通事件用 `1`，未填写时 ROS 请求中 `uint8` 的初值为 `0`。

- 未启动返回 `NotStarted`。空 `event_id`、超出 `0` 到 `3` 的优先级、无效参数会得到 `InvalidArgument`。
- 同优先级先进先出。队列达到上限时，低、普通、高优先级的新事件会收到 `QueueFull`。紧急事件优先挤出最低优先级桶中最早的非紧急事件，若队列里只有紧急事件，仍会入队并可能超过配置容量。
- `priority` 控制队列调度。状态图中规则的匹配优先级由建图代码单独指定。巡检示例的 `ev.estop` 在 ROS 请求中使用 `priority: 3`。

示例见[投递事件](ros2_tutorial.md#投递事件)。

### SwitchTask

`~/switch_task` · [easy_sm_msgs/srv/SwitchTask.srv](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_msgs/srv/SwitchTask.srv)

```text
uint8 PREEMPT_REJECT_IF_BUSY=0
uint8 PREEMPT_GRACEFUL=1
uint8 PREEMPT_FORCE_IMMEDIATE=2

string target_state
uint8 preempt_policy
KeyValue[] params
string reason
---
bool accepted
string previous_state
int32 error_code
string message
```

向注册状态发起直接切换，`reason` 可用于记录原因，`params` 使用 [KeyValue](#keyvalue)。`previous_state` 是服务收到请求时读取的叶子标识。`accepted=true` 表示核心已返回切换成功，不代表目标任务已完成。

| `preempt_policy` | 核心策略 | 行为 |
|---|---|---|
| `0` | `RejectIfBusy` | 正在抢占或上次更新结果为 `Running` 时拒绝 |
| `1` | `Graceful` | 检查拦截器和待退出状态能否被抢占，允许异步收尾 |
| `2` | `ForceImmediate` | 以紧急优先级调度，跳过前置拦截器、可抢占性检查与异步等待 |

建议显式填写 `preempt_policy`。ROS 请求中的默认数值为 `0`，C++ `switchTaskAsync` 的默认参数为 `Graceful`。若核心禁用直接切换（`allow_direct_task_switch=false`），所有策略都会收到 `TransitionRejected`。

未运行时返回 `NotStarted`。空目标、策略值大于 `2` 或非法参数会得到 `InvalidArgument`。允许直接切换时，未注册的目标或隐式根状态 `root` 会得到 `StateNotFound`。桥接器调用 `switchTaskAsync` 后检查返回的 `std::future<ErrorCode>`。若结果已就绪，立即响应。否则保留请求，由定时器轮询并调用 `send_response` 返回结果。关闭自动驱动后，应用仍需自己推进核心才能完成切换。

示例见[切换任务](ros2_tutorial.md#切换任务)。

### GetStatus

`~/get_status` · [easy_sm_msgs/srv/GetStatus.srv](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_msgs/srv/GetStatus.srv)

```text
bool include_blackboard
---
StateMachineStatus status
KeyValue[] blackboard_summary
```

`include_blackboard=false` 时 `blackboard_summary` 为空。设为 `true` 时，返回根黑板经 [blackboardToKeyValues](#keyvalue) 转换的摘要。局部状态数据、事件参数不会自动出现在这里。状态机未启动时仍可查询 `status.running`。

### ListStates

`~/list_states` · [easy_sm_msgs/srv/ListStates.srv](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_msgs/srv/ListStates.srv)

```text
string graph_format
---
string[] states
string graph_text
```

`states` 按注册顺序返回状态标识，不含隐式根状态 `root`。`graph_format` 为空或为 `mermaid` 时使用 `MermaidExporter`，为 `dot` 时使用 `DotExporter`。其他值会记录警告并将 `graph_text` 置空，仍返回状态列表。

## 动作

### ExecuteTask

`~/execute_task` · [easy_sm_msgs/action/ExecuteTask.action](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_msgs/action/ExecuteTask.action)

```text
string target_state
KeyValue[] params
float32 timeout_sec
---
bool success
string final_state
int32 error_code
string message
---
StateInfo current_state
float32 progress
```

`~/execute_task` 将目标交给 `switchTaskAsync`，固定使用 `Graceful`，然后跟踪目标状态从进入到退出。只需要确认状态切换时可以直接调用 [SwitchTask](#switchtask)。

**受理条件**　状态机正在运行，`target_state` 非空且已注册，`params` 格式合法，`timeout_sec` 是非负有限数。条件不满足时直接拒绝目标。每个桥接器同时跟踪一个动作目标，新目标受理后会中止旧目标，旧结果为 `PreemptRejected`。

**超时与反馈**　从受理时起用 `std::chrono::steady_clock` 计时，等待切换的时间也计入。定时器检查时限并发布 `current_state`。设定正时限后，`progress` 取耗时与时限的比值，限制在 `0.0` 至 `0.99`。`timeout_sec=0` 关闭桥接侧超时，执行期间反馈 `0.5`。成功结束时反馈 `1.0`。该值不衡量实际导航距离或工作量。

**结束条件**　进入目标后还要观察到目标退出。复合目标内部的子状态切换通常不会结束动作。成功或失败的 `final_state` 可指向任务退出后的下一个叶子状态。

| 发生的情况 | 动作结果 | `error_code` |
|---|---|---|
| 目标经 `__sm.state.succeeded` 退出，如 `onDone` | `SUCCEEDED`，`success=true` | `Ok` |
| 目标经 `__sm.state.failed` 退出 | `ABORTED` | `InternalError` |
| 目标经 `__sm.state.timeout` 退出，或桥接侧时限到达 | `ABORTED` | `Timeout` |
| 其他事件引发目标退出，或被新目标取代 | `ABORTED` | `PreemptRejected` |
| 切换失败 | `ABORTED` | 核心返回的具体错误码 |
| 状态机停止或重置 | `ABORTED` | `NotStarted` |
| 客户端取消生效 | `CANCELED` | `PreemptRejected` |

桥接侧超时只终止动作跟踪，不会自动切换状态。客户端取消时，只有在 [BridgeOptions](#bridgeoptions) 中设置了非空 `cancel_fallback_state` 且状态机仍在运行，桥接器才另发一次 `Graceful` 切换请求。取消结果不保证回退请求也已完成。

示例见[超时反馈](ros2_tutorial.md#跟踪动作)和[成功结束](ros2_tutorial.md#接入自己的节点)。

## 错误码

`PostEvent`、`SwitchTask` 和 `ExecuteTask` 的 `error_code` 对应 [easy_sm::core::ErrorCode](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_core/include/easy_sm/core/types.hpp)。`message` 提供可读说明，分支判断建议使用数值和相应的结果字段。

| 数值 | 枚举 | 含义 |
|---|---|---|
| 0 | `Ok` | 操作成功 |
| 1 | `NotStarted` | 尚未运行或运行已停止 |
| 2 | `AlreadyStarted` | 已启动 |
| 3 | `StateNotFound` | 目标状态不存在 |
| 4 | `DuplicateState` | 状态标识重复 |
| 5 | `InvalidHierarchy` | 层次结构不合法 |
| 6 | `TransitionRejected` | 转移被拒绝或禁止直接切换 |
| 7 | `PreemptRejected` | 抢占被拒绝、目标被替换或动作已取消 |
| 8 | `QueueFull` | 入队失败或排队中的请求被挤出 |
| 9 | `TypeMismatch` | 黑板值类型不符 |
| 10 | `KeyNotFound` | 黑板键不存在 |
| 11 | `InvalidArgument` | 请求参数不合法 |
| 12 | `Timeout` | 操作超时 |
| 13 | `InternalError` | 核心内部错误或动作跟踪的任务失败 |

## 桥接与节点

### RosStateMachineBridge

头文件 [easy_sm_ros/ros_bridge.hpp](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_ros/include/easy_sm_ros/ros_bridge.hpp)。把已构建的状态机挂到一个节点上，向 ROS 发布状态和转移，受理服务与动作请求。普通节点示例见[接入自己的节点](ros2_tutorial.md#接入自己的节点)。

以下签名省略命名空间。`Node` 为 `rclcpp::Node`，`LifecycleNode` 为 `rclcpp_lifecycle::LifecycleNode`。`StateMachine`、`StateMachineOptions`、`ErrorCode` 等核心类型位于 `easy_sm::core`。

```cpp
// 创建使用节点时钟、日志器的核心配置
static StateMachineOptions makeStateMachineOptions(
    const RosNodeInterfaces& node_interfaces,
    std::string machine_name = "easy_sm",
    std::size_t max_event_queue_size = 256,
    bool allow_direct_task_switch = true);

// 三种构造入口分别接收普通节点、生命周期节点或节点接口集合
RosStateMachineBridge(const Node::SharedPtr& node,
                      std::shared_ptr<StateMachine> state_machine,
                      BridgeOptions options = BridgeOptions());
RosStateMachineBridge(const LifecycleNode::SharedPtr& node,
                      std::shared_ptr<StateMachine> state_machine,
                      BridgeOptions options = BridgeOptions());
RosStateMachineBridge(RosNodeInterfaces node_interfaces,
                      std::shared_ptr<StateMachine> state_machine,
                      BridgeOptions options = BridgeOptions());
```

`makeStateMachineOptions` 将 [RosClock](#rosclock) 和 [RosLogger](#roslogger) 注入建图配置。请在 `StateMachineBuilder` 构造前调用。桥接器不会替换已构建状态机的时钟或日志器。构造时节点接口不完整、状态机为空或频率不合法都会抛出 `std::invalid_argument`。

| 方法 | 返回值 | 说明 |
|---|---|---|
| `start()` | `ErrorCode` | 启动核心并发布快照。核心返回 `Ok` 或 `AlreadyStarted` 时都会启用定时器 |
| `stop()` | `ErrorCode` | 停止定时器和核心，处理尚未响应的切换与动作，发布停机快照 |
| `reset()` | `ErrorCode` | 停止定时器，重置核心、事件队列和历史，清理未完成请求并发布快照 |
| `publishStatus()` | `void` | 主动向 `~/status` 发布一次 |
| `bindLifecycleNode(const LifecycleNode::SharedPtr& node)` | `void` | 注册[生命周期回调](#lifecyclenode)，空指针抛出 `std::invalid_argument` |
| `stateMachine() const noexcept` | `std::shared_ptr<StateMachine>` | 访问受控核心 |
| `options() const noexcept` | `const BridgeOptions&` | 读取当前桥接配置 |

构造时即创建端点并发布初始快照。普通节点一般在 `start()` 后运行执行器。桥接器不可复制，析构时注销观测器、停用定时器并停止仍在运行的核心。

### BridgeOptions

头文件 [easy_sm_ros/ros_bridge.hpp](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_ros/include/easy_sm_ros/ros_bridge.hpp)。构造桥接器时传入。下表列出 C++ 配置字段，独立节点可通过 ROS 设置的参数另见 [SmNode](#smnode)。

| 字段 | 类型 | 默认值 | 行为 |
|---|---|---|---|
| `tick_rate_hz` | `double` | `20.0` | 自动调用 `tick()` 的频率 |
| `status_publish_rate_hz` | `double` | `5.0` | 周期发布状态快照的频率 |
| `namespace_prefix` | `std::string` | `"~/"` | 作用于两个话题、四个服务和一个动作 |
| `use_separate_callback_groups` | `bool` | `true` | 为未指定回调组的定时器、服务、动作分别创建组 |
| `tick_callback_group` | `rclcpp::CallbackGroup::SharedPtr` | 空 | 两个定时器共用，自动创建时为 `MutuallyExclusive` |
| `service_callback_group` | `rclcpp::CallbackGroup::SharedPtr` | 空 | 四个服务共用，自动创建时为 `Reentrant` |
| `action_callback_group` | `rclcpp::CallbackGroup::SharedPtr` | 空 | 动作服务端使用，自动创建时为 `Reentrant` |
| `auto_bind_lifecycle` | `bool` | `true` | 通过生命周期节点指针构造时自动注册回调 |
| `cancel_fallback_state` | `std::string` | `""` | 动作被客户端取消后尝试切换的状态，空字符串禁用回退 |

**频率**　两个值必须为非负有限数。正频率换算为周期后，最小周期为 1 ms。定时器使用墙钟，即使仿真时钟暂停也能被执行器调度。

- `tick_rate_hz=0.0` 时，桥接器只用 20 ms 定时器检查延迟服务响应和动作进度。它不会消费核心事件队列。应用需自行调用 `tick()`，或在仅处理事件时调用 `processEvents()`。后者不会执行状态的周期更新和驻留超时检查。
- `status_publish_rate_hz=0.0` 关闭周期发布。启动、转移等引发的状态发布和 `publishStatus()` 仍可用。

**名称**　空前缀使用相对名称，例如 `status`。`"~"` 归一化为 `"~/"`，`"custom"` 变为 `"custom/"`，`"/fleet"` 变为 `"/fleet/"`。节点在 `/robot` 命名空间且名为 `task_host` 时，`~/status` 对应 `/robot/task_host/status`，`custom/status` 对应 `/robot/custom/status`。

**回调组**　显式提供的回调组优先。关闭自动分组后，未指定的回调组使用节点默认设置。`MultiThreadedExecutor` 可让不同回调组并发运行，状态回调中应避免阻塞等待同一执行器的结果。

```mermaid
flowchart LR
    client["ROS 客户端"]
    services["服务回调组<br/>Reentrant"]
    actions["动作回调组<br/>Reentrant"]
    timers["定时器回调组<br/>MutuallyExclusive"]
    core["StateMachine"]
    observer["状态机观测器"]
    client <--> services
    client <--> actions
    services --> core
    actions --> core
    timers --> core
    core --> observer
    observer -->|"~/status 和 ~/transitions"| client
```

### LifecycleNode

使用 `LifecycleNode::SharedPtr` 构造桥接器时默认绑定以下回调。传入 `RosNodeInterfaces` 只会传递接口集合。手动注册时用 `bindLifecycleNode(node)`，若应用自行管理生命周期，可在构造时设置 `auto_bind_lifecycle=false`。

| 节点回调 | 桥接器行为 |
|---|---|
| `on_configure` | 调用 `publishStatus()`，不启动核心 |
| `on_activate` | 调用 `start()`，接受 `Ok` 和 `AlreadyStarted` |
| `on_deactivate` | 调用 `stop()`，接受 `Ok` 和 `NotStarted` |
| `on_cleanup` | 调用 `reset()`，成功时核心已停机且历史已清空 |
| `on_shutdown` | 调用 `stop()` |

未激活期间可查询快照和状态图。若核心未运行，投递和切换服务返回 `NotStarted`，动作目标会被拒绝。

### SmNode

头文件 [easy_sm_ros/sm_node.hpp](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_ros/include/easy_sm_ros/sm_node.hpp)。独立程序 `ros2 run easy_sm_ros sm_node` 使用 `MultiThreadedExecutor` 运行普通节点 `easy_sm_node`。

```cpp
// 可选注入应用事先构建的状态机
explicit SmNode(const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions(),
                std::shared_ptr<easy_sm::core::StateMachine> custom_state_machine = nullptr);
```

`bridge() noexcept` 返回 `RosStateMachineBridge&`，`stateMachine() const noexcept` 返回受控核心的共享指针，`shutdown()` 停止桥接器和核心。以下 ROS 参数在构造时读取，运行后修改参数不会重建桥接器。

| ROS 参数 | 类型 | 默认值 | 说明 |
|---|---|---|---|
| `machine_name` | `string` | `"easy_sm_node"` | 默认状态机的实例名，修改它不会重命名 ROS 节点 |
| `tick_rate_hz` | `double` | `20.0` | [自动调度频率](#bridgeoptions) |
| `status_publish_rate_hz` | `double` | `5.0` | 状态周期发布频率 |
| `namespace_prefix` | `string` | `"~/"` | 端点名称前缀 |
| `max_event_queue_size` | `integer` | `256` | 默认状态机的队列容量，非正值按 `1` 处理 |
| `autostart` | `bool` | `true` | 构造时自动启动。设为 `false` 后可在 C++ 中调用 `node->bridge().start()` |

传入 `custom_state_machine` 时，实例名和队列容量沿用自定义状态机的构建配置。没有传入时，使用[内置演示状态图](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_ros/src/sm_node.cpp)，初始状态是 `idle`。

| 源状态 | 事件 | 目标状态 |
|---|---|---|
| `idle` | `ev.start` | `working` |
| `working` | `ev.charge` | `charging` |
| `charging` | `ev.done` | `idle` |
| `working` | 内置成功事件（`onDone`） | `idle` |
| 任意状态 | `ev.estop` | `estop` |
| `estop` | `ev.reset` | `idle` |

内置 `working` 状态没有自动返回成功的更新逻辑。`ev.done` 是 `charging` 的普通事件，与动作的成功终结事件不同。可参考[演示超时](ros2_tutorial.md#跟踪动作)。

## 节点与状态适配器

### RosNodeInterfaces

头文件 [easy_sm_ros/ros_node_interfaces.hpp](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_ros/include/easy_sm_ros/ros_node_interfaces.hpp)。构造函数接收 `rclcpp::Node::SharedPtr` 或 `rclcpp_lifecycle::LifecycleNode::SharedPtr`，空节点指针会抛出 `std::invalid_argument`。默认构造得到空集合，`bool isValid() const noexcept` 在九个接口都有效时返回 `true`。

| 成员 | 用途 |
|---|---|
| `node_base`、`node_graph` | 节点标识、回调组与图发现 |
| `node_clock`、`node_logging` | 节点时间与日志输出 |
| `node_parameters`、`node_services` | 参数与服务 |
| `node_timers`、`node_topics`、`node_waitables` | 定时器、话题和动作所需的可等待对象 |

每个成员均为对应 `rclcpp::node_interfaces` 接口的共享指针，可通过 `get_node_*_interface() const noexcept` 访问，例如 `get_node_clock_interface()`。

### RosClock

头文件 [easy_sm_ros/ros_clock.hpp](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_ros/include/easy_sm_ros/ros_clock.hpp)。实现 `easy_sm::core::IClock`。构造时可传入 `rclcpp::Clock::SharedPtr`、`NodeClockInterface::SharedPtr`、`RosNodeInterfaces`、普通节点或生命周期节点的共享指针。传入空时钟或空接口抛出 `std::invalid_argument`。

- `easy_sm::core::TimePoint now() const` 返回已采样到的最大非负时间。互斥锁保护内部记录。开启 `use_sim_time` 后，若尚未收到有效的 `/clock` 且没有更早的正值，返回零时刻。时钟回拨时，计时要等到 ROS 时间追上此前的最大值才继续推进。
- `rclcpp::Clock::SharedPtr rosClock() const noexcept` 返回底层时钟。

使用此时钟时，核心状态驻留和超时跟随 ROS 时间。[ExecuteTask](#executetask) 自身的超时使用独立的单调时钟。

### RosLogger

头文件 [easy_sm_ros/ros_logger.hpp](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_ros/include/easy_sm_ros/ros_logger.hpp)。实现 `easy_sm::core::ILogger`。构造时可传入 `rclcpp::Logger`、`NodeLoggingInterface::SharedPtr`、`RosNodeInterfaces`、普通节点或生命周期节点的共享指针。

`debug`、`info`、`warn`、`error` 均接收 `const std::string&` 并返回 `void`。方法使用固定的 `"%s"` 格式串转发给对应的 `RCLCPP_*` 宏。`rclcpp::Logger rosLogger() const noexcept` 返回底层日志器的副本。

### RosStateBase

头文件 [easy_sm_ros/ros_state_base.hpp](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_ros/include/easy_sm_ros/ros_state_base.hpp)。继承 `easy_sm::core::StateBase`，为业务状态提供节点接口。以下三种构造入口也适用于下方两个模板的第二个参数。传入空节点指针或不完整的接口集合会抛出 `std::invalid_argument`。

```cpp
// 创建可访问 ROS 接口的状态
RosStateBase(easy_sm::core::StateId id, RosNodeInterfaces interfaces);
RosStateBase(easy_sm::core::StateId id, const rclcpp::Node::SharedPtr& node);
RosStateBase(easy_sm::core::StateId id,
             const rclcpp_lifecycle::LifecycleNode::SharedPtr& node);

// 访问节点接口、日志器和原始 ROS 时钟
const RosNodeInterfaces& nodeInterfaces() const noexcept;
const RosNodeInterfaces& node() const noexcept;
rclcpp::Logger logger() const;
rclcpp::Clock::SharedPtr rosClock() const;
```

`node()` 是 `nodeInterfaces()` 的别名，返回接口集合的只读引用。

### RosActionState

头文件 [easy_sm_ros/ros_action_state.hpp](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_ros/include/easy_sm_ros/ros_action_state.hpp)。`RosActionState<ActionT>` 是**客户端基类**——让状态机里的某个状态去调用外部 ROS 2 Action（例如让机器人去调 Nav2 导航）。注意区别方向：外部节点命令本状态机执行任务用的是 [桥接器的 ExecuteTask 服务端](#executetask)，而状态机内部主动调用别的 Action 用 `RosActionState`。

```cpp
// 状态进入时向指定的动作服务端发送目标
RosActionState(easy_sm::core::StateId id,
               RosNodeInterfaces node_interfaces,
               std::string action_name,
               rclcpp::CallbackGroup::SharedPtr callback_group = nullptr);
```

`action_name` 为空抛出 `std::invalid_argument`。`actionName()` 返回动作名的只读引用，`actionClient()` 返回 `rclcpp_action::Client<ActionT>` 的共享指针，`hasActiveGoal()` 表示已有尚未结束的目标句柄。

| 受保护虚函数 | 默认行为 |
|---|---|
| `Goal buildGoal(StateContext& ctx)` | 纯虚函数，由子类构造 `ActionT::Goal` |
| `void onServerUnavailable(StateContext& ctx)` | 进入时服务端尚未就绪，投递失败事件 |
| `void onGoalRejected(StateContext& ctx)` | 目标被拒绝，投递失败事件 |
| `void onFeedback(StateContext& ctx, const std::shared_ptr<const Feedback>& feedback)` | 默认不处理反馈 |
| `void onResult(StateContext& ctx, const WrappedResult& result)` | `ResultCode::SUCCEEDED` 投递成功事件，其余结果投递失败事件 |

用 `std::make_shared` 创建子类实例并交给 `builder.addState`。模板借助 `std::enable_shared_from_this` 在异步回调中持有弱引用。每次进入状态时记录 `ctx.epoch()`，回调检查对应世代。覆写结果处理时，请按业务含义检查返回值，并用 `ctx.postEventIfCurrent(ctx.epoch(), event_id)` 投递结果。

收到抢占请求后，已结束的目标返回 `PreemptAck::Immediate`。仍在进行的目标异步发送 `async_cancel_goal` 并返回 `PreemptAck::AsyncCleanup`，尚未拿到句柄时在受理后补发取消。退出时使本次世代失效，尝试取消未结束的目标，并对持有的句柄调用 `stop_callbacks`。

实际子类可参考 [NavigateToPoseState](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_examples/include/easy_sm_examples/patrol_states.hpp)。

### RosServiceState

头文件 [easy_sm_ros/ros_service_state.hpp](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_ros/include/easy_sm_ros/ros_service_state.hpp)。`RosServiceState<SrvT>` 是**客户端基类**——在进入状态时非阻塞调用外部 ROS 2 Service（例如标定或查询服务），自动处理弱引用防悬空、执行世代隔离与超时/退出时的挂起请求清理。

```cpp
// 指定服务名、请求超时和可选回调组
RosServiceState(easy_sm::core::StateId id,
                RosNodeInterfaces node_interfaces,
                std::string service_name,
                easy_sm::core::Duration request_timeout = easy_sm::core::Duration::zero(),
                rclcpp::CallbackGroup::SharedPtr callback_group = nullptr);
```

`service_name` 为空抛出 `std::invalid_argument`。`serviceName()` 返回服务名的只读引用，`serviceClient()` 返回 `rclcpp::Client<SrvT>` 的共享指针，`hasPendingRequest()` 表示请求已经发出且尚未结束。

| 受保护虚函数 | 默认行为 |
|---|---|
| `SharedRequest buildRequest(StateContext& ctx)` | 纯虚函数，返回请求共享指针。空请求触发失败 |
| `void onServiceUnavailable(StateContext& ctx)` | 进入时服务端未就绪，投递失败事件 |
| `void onResponse(StateContext& ctx, const SharedResponse& response)` | 非空响应投递成功事件，空响应投递失败事件 |
| `void onTimeout(StateContext& ctx)` | 记录请求超时警告 |

默认响应处理只判断响应指针是否为空。服务若通过 `response->success` 等字段表达业务结果，需要覆写 `onResponse` 并按当前世代投递相应的事件。

`request_timeout` 默认为零，设置正值后由 `onUpdate` 比较状态驻留时间。超时时移除挂起请求、使当前世代失效、调用此类的 `onTimeout(ctx)` 并返回 `UpdateResult::Failed`，因此建图时应使用 **`builder.onFail(...)`** 处理请求超时。`builder.onTimeout(...)` 对应核心的状态驻留超时。提前退出时也会清除尚未完成的本地请求，远端服务可能已经开始执行。

[返回端点速查](#端点速查) · [在节点中使用桥接器](ros2_tutorial.md#接入自己的节点) · [运行巡检示例](ros2_tutorial.md#模拟巡检)
