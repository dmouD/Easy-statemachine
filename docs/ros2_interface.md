# ROS 2 接口与集成设计

本文档描述独立 IDL 接口包 `easy_sm_msgs` 与组合式 ROS 2 Jazzy 适配层 `easy_sm_ros` 的完整接口规范、QoS 策略、回调组隔离模型、异步 Action/Service 状态封装以及 `LifecycleNode` 映射机制。

> 核心状态机 C++14 API 参见 [Core API 参考](core_api.md)，整体架构参见 [系统架构设计](architecture.md)。

---

## 1. 跨包 ABI 边界与组合式设计

- **`easy_sm_msgs`**：`ament_cmake` + `rosidl_default_generators` 纯接口包，仅依赖 `builtin_interfaces` 与 `action_msgs`，零 C++ 实现代码。
- **`easy_sm_ros`**：`ament_cmake` 组合式适配层（命名空间 `easy_sm::ros`，目标 `easy_sm_ros::easy_sm_ros`）。对外公共头文件严格保持 C++14 兼容风格，不向 `easy_sm_core` 传递任何 C++17 STL ABI 类型（如 `std::any`、`std::optional`、`std::string_view`），而在链接 ROS 2 Jazzy `rclcpp` 时以 C++17 编译。
- **`Node` 与 `LifecycleNode` 统一抽象**：通过 `RosNodeInterfaces` 聚合 `rclcpp::node_interfaces` 的九大接口指针，使 `RosStateBase`、`RosActionState<ActionT>`、`RosServiceState<SrvT>`、`RosClock`、`RosLogger` 与 `RosStateMachineBridge` 无需模板化节点类型即可同时适配 `rclcpp::Node` 和 `rclcpp_lifecycle::LifecycleNode`。

---

## 2. `easy_sm_msgs` IDL 接口契约

### 2.1 消息定义（`.msg`）

#### `easy_sm_msgs/msg/KeyValue.msg`

用于远程下发任务参数与导出黑板摘要：

```text
string key        # 参数或黑板键名
string value      # 字符串化后的参数或黑板值
string type_hint  # 可选类型提示（如 bool、int、int64、double、string）
```

#### `easy_sm_msgs/msg/StateInfo.msg`

用于表示当前活跃层次化状态栈快照：

```text
string leaf_state          # 当前所处的叶子状态标识
string[] active_path       # 从根到当前叶子的活跃状态路径列表
float64 time_in_state_sec  # 在当前状态中的累计驻留时间（秒，桥接器钳位 >= 0.0）
bool is_preempting         # 是否正处于异步抢占清理阶段
```

#### `easy_sm_msgs/msg/TransitionEvent.msg`

用于实时发布状态转移或被拒绝事件审计记录：

```text
builtin_interfaces/Time stamp  # 转移或拒绝事件发生的时间戳
string from_state              # 源叶子状态标识
string to_state                # 目标叶子状态标识
string event_id                # 触发本次转移的事件标识
string reason                  # 状态转移说明或被拒绝原因
bool accepted                  # 本次状态转移是否被接受执行
```

#### `easy_sm_msgs/msg/StateMachineStatus.msg`

用于状态机整体观测快照：

```text
string name                 # 状态机实例名称
bool running                # 状态机当前是否处于运行状态
StateInfo state             # 当前活跃状态详细信息快照
string[] available_events   # 当前活跃状态链及全局规则可响应的事件列表
```

### 2.2 服务定义（`.srv`）

#### `easy_sm_msgs/srv/PostEvent.srv`

向状态机队列投递带优先级与可选参数的事件：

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

- **校验与错误行为**：未运行时返回 `NotStarted`；空 `event_id`、`priority > 3` 或非法 `params` 返回 `InvalidArgument`；满队时普通优先级返回 `QueueFull`，`PRIORITY_CRITICAL` 按核心队列策略挤出低优事件。

#### `easy_sm_msgs/srv/SwitchTask.srv`

按指定抢占策略向目标任务状态切换（基于 `switchTaskAsync` + 非阻塞定时器轮询回执）：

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

- **非阻塞延迟响应**：`RosStateMachineBridge` 在收到 `SwitchTask` 请求时使用 `rclcpp::Service<SwitchTask>::send_response` 延迟应答机制，服务回调线程立即返回而不阻塞等待 `tick()` 定时器，从根本上避免在单/多线程执行器下发生死锁。

#### `easy_sm_msgs/srv/GetStatus.srv`

查询当前状态机快照及可选黑板键值摘要：

```text
bool include_blackboard
---
StateMachineStatus status
KeyValue[] blackboard_summary
```

#### `easy_sm_msgs/srv/ListStates.srv`

查询所有已注册状态列表及可选可视化拓扑文本：

```text
string graph_format
---
string[] states
string graph_text
```

- **`graph_format` 取值**：`""`（空字符串，默认等价于 `"mermaid"`，返回 `MermaidExporter` 文本）、`"mermaid"`（返回 `MermaidExporter` 文本）或 `"dot"`（返回 `DotExporter` 文本）；未知格式打印 `RCLCPP_WARN` 并返回空 `graph_text`。

### 2.3 动作定义（`.action`）

#### `easy_sm_msgs/action/ExecuteTask.action`

异步触发目标任务状态并持续上报驻留状态与进度，支持超时、取消与抢占感知：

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

- **执行与反馈语义**：
  - `ExecuteTask` 接收目标前校验状态机是否运行、目标状态是否非空且已注册、`timeout_sec` 非负且非 NaN、`params` 格式合法。
  - 若已有活跃 `ExecuteTask` 目标，新目标会立即中止旧目标（`ErrorCode::PreemptRejected`，`"Superseded by new ExecuteTask goal"`）。
  - 自受理目标起（`handleExecuteAccepted` 记录 `std::chrono::steady_clock::now()` 起始时间），在每次 `onTickTimer` 触发 `processActiveExecuteGoal()` 时（含到达目标状态前的抢占切换阶段）均按单调墙钟 `std::chrono::steady_clock` 计算耗时、检查 `timeout_sec` 超时并发布反馈进度：`timeout_sec > 0` 时按已耗时比例在 `[0.0, 0.99]` 线性推进，任务成功终结时发布 `1.0`；`timeout_sec == 0` 时反馈 `0.5`。
  - 客户端发送 Cancel 请求时返回 `CANCELED`；若配置了非空 `BridgeOptions::cancel_fallback_state` 且状态机仍在运行，自动发起 `switchTaskAsync(cancel_fallback_state, PreemptPolicy::Graceful)` 回退到安全状态。

---

## 3. `easy_sm_ros` 核心适配器类

### 3.1 `RosNodeInterfaces`（`easy_sm_ros/ros_node_interfaces.hpp`）

封装 ROS 2 节点九大核心接口 `SharedPtr`，兼容 `rclcpp::Node::SharedPtr` 与 `rclcpp_lifecycle::LifecycleNode::SharedPtr`（传入空指针抛出 `std::invalid_argument`）：

- 成员字段：`node_base`、`node_clock`、`node_graph`、`node_logging`、`node_parameters`、`node_services`、`node_timers`、`node_topics`、`node_waitables`
- 辅助方法：`bool isValid() const noexcept` 以及全套 `get_node_*_interface() const noexcept` 适配方法（可直接传入 `rclcpp::create_publisher` / `rclcpp_action::create_client` 等标准工厂函数）。

### 3.2 `RosClock`（`easy_sm_ros/ros_clock.hpp`）

继承 `easy_sm::core::IClock`，将 `rclcpp::Clock::SharedPtr` 映射为单调 `TimePoint`：

- 支持 5 种构造函数：`rclcpp::Clock::SharedPtr`、`NodeClockInterface::SharedPtr`、`RosNodeInterfaces`、`rclcpp::Node::SharedPtr`、`rclcpp_lifecycle::LifecycleNode::SharedPtr`（空指针抛出 `std::invalid_argument`）。
- **`use_sim_time` 与高水位单调保护**：
  - 当开启 `use_sim_time` 且 `/clock` 尚未发布（纳秒时间 `<= 0`）时，钳位返回零时刻 `TimePoint()`。
  - 内部通过 `std::mutex` 维护 `last_ns_` 高水位线；当 `/clock` 发生倒退或跳变回退时，保持返回 `last_ns_`，确保核心状态机 `timeInState()` 与超时判定永不出现负持续时间。

### 3.3 `RosLogger`（`easy_sm_ros/ros_logger.hpp`）

继承 `easy_sm::core::ILogger`，将 `debug` / `info` / `warn` / `error` 转发至 `rclcpp::Logger`：

- 支持 `rclcpp::Logger`、`NodeLoggingInterface::SharedPtr`、`RosNodeInterfaces`、`Node::SharedPtr`、`LifecycleNode::SharedPtr` 五种构造重载。
- 内部不维护额外 `std::mutex`，而是固定采用 `"%s"` 格式化参数直接调用 `rclcpp` 线程安全的 `RCLCPP_DEBUG` / `RCLCPP_INFO` / `RCLCPP_WARN` / `RCLCPP_ERROR` 宏（由底层 `rclcpp`/`rcutils` 保证多线程并发日志安全），同时杜绝消息文本含有 `%s` / `%n` 时触发格式化字符串漏洞。

### 3.4 `RosStateBase`（`easy_sm_ros/ros_state_base.hpp`）

继承 `easy_sm::core::StateBase`，向自定义 ROS 状态注入节点接口与常用便捷访问器：

```cpp
class RosStateBase : public easy_sm::core::StateBase {
 public:
  RosStateBase(easy_sm::core::StateId id, RosNodeInterfaces interfaces);
  RosStateBase(easy_sm::core::StateId id, const rclcpp::Node::SharedPtr& node);
  RosStateBase(easy_sm::core::StateId id,
               const rclcpp_lifecycle::LifecycleNode::SharedPtr& node);

  const RosNodeInterfaces& nodeInterfaces() const noexcept;
  const RosNodeInterfaces& node() const noexcept;
  rclcpp::Logger logger() const;
  rclcpp::Clock::SharedPtr rosClock() const;
};
```

- 构造函数在 `interfaces.isValid()` 为 `false`（或传入空节点指针）时抛出 `std::invalid_argument`；`nodeInterfaces()` 与 `node()` 访问器均标记为 `noexcept`。

### 3.5 `RosActionState<ActionT>`（`easy_sm_ros/ros_action_state.hpp`）

面向外部 ROS 2 Action 服务器的异步抢占状态模板基类，继承 `RosStateBase` 与 `std::enable_shared_from_this<RosActionState<ActionT>>`：

- **构造函数**：`(StateId id, RosNodeInterfaces / Node::SharedPtr / LifecycleNode::SharedPtr, std::string action_name, rclcpp::CallbackGroup::SharedPtr callback_group = nullptr)`（空 `action_name` 抛出 `std::invalid_argument`）。
- **状态查询接口**：`actionName()`、`actionClient()`、`hasActiveGoal()`。
- **子类需实现/覆写的虚钩子**：
  - `virtual Goal buildGoal(StateContext& ctx) = 0;`
  - `virtual void onServerUnavailable(StateContext& ctx);`（默认按世代投递 `kEventStateFailed`）
  - `virtual void onGoalRejected(StateContext& ctx);`（默认按世代投递 `kEventStateFailed`）
  - `virtual void onFeedback(StateContext& ctx, const std::shared_ptr<const Feedback>& feedback);`
  - `virtual void onResult(StateContext& ctx, const WrappedResult& result);`（默认按 `ResultCode::SUCCEEDED` 投递 `kEventStateSucceeded` 或 `kEventStateFailed`）
- **核心防竞态与抢占机制**：
  - **`ExecutionEpoch` 隔离**：`onEnter` 记录 `enter_epoch = ctx.epoch()`；所有 Goal Response、Feedback、Result、Cancel 回调同时携带 `weak_ptr` 与 `enter_epoch`，若 `enter_epoch != active_epoch_` 则立即丢弃回调，并通过 `ctx.postEventIfCurrent(enter_epoch, ...)` 向核心队列双重验明正身。
  - **两阶段取消**：`onPreemptRequested` 在有活跃句柄时调用 `async_cancel_goal` 并返回 `PreemptAck::AsyncCleanup`；若句柄尚未接受（`goal_response_callback` 尚未到达），置位 `cancel_requested_before_accept_ = true`，待服务端返回句柄后立即补发取消。
  - **`onExit` 兜底清理**：无论正常退出还是 `ForceImmediate` 强切退出，`onExit` 均将 `active_epoch_ = 0`，对未终结目标尽力发送取消并调用 `client_->stop_callbacks(gh)` 阻断后续回调。

### 3.6 `RosServiceState<SrvT>`（`easy_sm_ros/ros_service_state.hpp`）

面向外部 ROS 2 Service 的非阻塞调用状态模板基类：

- **构造函数**：`(StateId id, RosNodeInterfaces / Node::SharedPtr / LifecycleNode::SharedPtr, std::string service_name, Duration request_timeout = Duration::zero(), CallbackGroup::SharedPtr callback_group = nullptr)`。
- **状态查询接口**：`serviceName()`、`serviceClient()`、`hasPendingRequest()`。
- **子类虚钩子**：`buildRequest(ctx) = 0`、`onServiceUnavailable(ctx)`、`onResponse(ctx, response)`、`onTimeout(ctx)`。
- **超时与内存泄漏防护**：当配置了 `request_timeout > 0` 且在 `onUpdate` 中检测到超时，或因抢占提前进入 `onExit` 时，均会清空 `active_epoch_ = 0` 并调用 `client_->remove_pending_request(req_id)` 清理 `rclcpp::Client` 内部挂起请求表，超时时返回 `UpdateResult::Failed`。

---

## 4. `RosStateMachineBridge`（`easy_sm_ros/ros_bridge.hpp`）与 `SmNode`

### 4.1 端点、QoS 策略与回调组隔离

```mermaid
flowchart LR
    EXT["ROS 2 外部调用方<br/>(CLI / Nav2 / 上层调度器)"]
    BRIDGE["RosStateMachineBridge"]

    subgraph CB["CallbackGroup 隔离"]
        CB_T["tick_callback_group<br/>(MutuallyExclusive)<br/>tick_timer_ & status_timer_"]
        CB_S["service_callback_group<br/>(Reentrant)<br/>~/post_event ~/switch_task<br/>~/get_status ~/list_states"]
        CB_A["action_callback_group<br/>(Reentrant)<br/>~/execute_task"]
    end

    SM["easy_sm::core::StateMachine<br/>(driver_mutex_ RTC 引擎)"]

    EXT <--> CB_S
    EXT <--> CB_A
    BRIDGE --> CB_T
    CB_T --> SM
    CB_S --> SM
    CB_A --> SM
    SM -. "IStateMachineObserver" .-> BRIDGE
    BRIDGE -- "~/status & ~/transitions" --> EXT
```

`RosStateMachineBridge` 与 `BridgeOptions`（`easy_sm_ros/ros_bridge.hpp`）默认配置与端点明细：

| 类别 | 默认端点名（`namespace_prefix = "~/"`） | 消息/接口类型 | QoS / 回调组策略 |
|---|---|---|---|
| 状态快照发布 | `~/status` | `easy_sm_msgs/msg/StateMachineStatus` | `QoS(1).transient_local().reliable()`（Latched 最新状态） |
| 转移事件审计发布 | `~/transitions` | `easy_sm_msgs/msg/TransitionEvent` | `QoS(64).reliable()` |
| 事件投递服务 | `~/post_event` | `easy_sm_msgs/srv/PostEvent` | `Reentrant` 回调组（当 `use_separate_callback_groups == true`） |
| 任务切换服务 | `~/switch_task` | `easy_sm_msgs/srv/SwitchTask` | `Reentrant` 回调组 + 非阻塞延迟响应（定时器结算回执） |
| 状态查询服务 | `~/get_status` | `easy_sm_msgs/srv/GetStatus` | `Reentrant` 回调组 |
| 拓扑列表服务 | `~/list_states` | `easy_sm_msgs/srv/ListStates` | `Reentrant` 回调组 |
| 任务执行动作服务 | `~/execute_task` | `easy_sm_msgs/action/ExecuteTask` | `Reentrant` 回调组 + 定时器非阻塞跟踪进度与超时 |
| 周期驱动定时器 | `tick_timer_`（`tick_rate_hz = 20.0`） | `rclcpp::create_wall_timer` | `MutuallyExclusive` 回调组（即使 `/clock` 暂停也能继续推进状态机与结算延迟请求；`<= 0` 时启用 20ms 结算定时器） |
| 状态发布定时器 | `status_timer_`（`status_publish_rate_hz = 5.0`） | `rclcpp::create_wall_timer` | `MutuallyExclusive` 回调组 |

- **名称前缀规范化**：`""` 保持相对名称（如 `status`），`"~"` 规范化为 `"~/"`，`"custom"` 规范化为 `"custom/"`。
- **黑板键值转换辅助函数**：
  - `applyKeyValuesToBlackboard(kvs, bb, err_msg*)`：采用**两阶段原子写入**——先预校验全部条目（拒绝空 `key`、未知 `type_hint`、非法布尔值、超 `INT_MIN..INT_MAX` 整数以及 `NaN`/`Inf` 浮点数），全部合法后再统一写入黑板，支持 `type_hint` 为 `""` / `"string"`、`"bool"`、`"int"`、`"int64"`、`"double"`。
  - `blackboardToKeyValues(bb)`：调用 `bb.dumpSummary(true)` 并按 `key` 字典序导出（`type_hint = "string"`）。

### 4.2 `LifecycleNode` 生命周期映射

当 `RosStateMachineBridge` 通过 `rclcpp_lifecycle::LifecycleNode::SharedPtr` 构造且 `BridgeOptions::auto_bind_lifecycle == true`（或显式调用 `bindLifecycleNode`）时，自动注册生命周期回调映射：

| `LifecycleNode` 回调 | 桥接器动作 | 核心状态机动作 |
|---|---|---|
| `on_configure` | 绑定后发布初始状态快照 `publishStatus()` | 保持未启动（`running = false`） |
| `on_activate` | `bridge->start()`（启动 `tick_timer_` / `status_timer_`） | `sm->start()` 进入初始状态 |
| `on_deactivate` | `bridge->stop()`（停止定时器并发布最新快照） | `sm->stop()` 退出活跃状态 |
| `on_cleanup` | `bridge->reset()`（清理桥接挂起请求） | `sm->reset()` 清空历史缓存与计时器 |
| `on_shutdown` | `bridge->stop()` | `sm->stop()` |

### 4.3 `SmNode` 与独立节点 `sm_node`

`easy_sm_ros` 提供 `SmNode`（`easy_sm_ros/sm_node.hpp`）及内置 `MultiThreadedExecutor` 可执行程序 `ros2 run easy_sm_ros sm_node`：

| ROS 参数名 | 类型 | 默认值 | 说明 |
|---|---|---|---|
| `machine_name` | `string` | `"easy_sm_node"` | 核心状态机实例名称 |
| `tick_rate_hz` | `double` | `20.0` | `BridgeOptions::tick_rate_hz` |
| `status_publish_rate_hz` | `double` | `5.0` | `BridgeOptions::status_publish_rate_hz` |
| `namespace_prefix` | `string` | `"~/"` | `BridgeOptions::namespace_prefix` |
| `max_event_queue_size` | `int` | `256` | 核心事件队列最大容量（`<= 0` 自动钳位为 `1`） |
| `autostart` | `bool` | `true` | 构造完成后是否立即启动桥接器与状态机 |

当构造 `SmNode` 未传入 `custom_state_machine` 时，默认构建 4 状态演示状态机（`idle` -> `working` -> `charging` + 全局 `ev.estop` -> `estop`），可直接通过 `~/post_event` 与 `~/switch_task` 服务交互验证。
