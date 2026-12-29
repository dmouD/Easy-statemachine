# 系统架构设计

[文档首页](index.md) · [核心概念](concepts.md) · [接口索引](api.md) · [按任务查用法](how_to.md)

本页解释一次转移如何匹配规则、退出旧状态、进入新状态，以及事件队列如何处理优先级和协作式抢占。内部成员名用于帮助阅读 C++ 实现，应用应使用公开接口。

> **先看大白话版（30 秒抓主干）**：刚接触状态机时不必死记下面这些内部结构名，只要记住 4 个直觉就行：
>
> 1. **活跃状态像嵌套打开的文件夹**：进入子状态时，它的父状态也同时处于活跃状态（存在 `active_stack_` 栈里），因此事件能从里向外“冒泡”共用父规则。
> 2. **转移只开关需要变动的那几层（LCA）**：同父的两个兄弟状态互切，父状态不动；跨分支切换才把旧父状态也关掉。
> 3. **一件事干完再干下一件（RTC）**：每次出队处理一条事件，都会完整走完匹配 → 退出 → 进入，回调里发新事件只会排队，绝不会中途插队递归。
> 4. **抢占分两步 + 号码牌（`epoch`）防串扰**：先礼貌通知旧任务安全收尾，收拾好了再真正切换，同时作废旧号码牌，防止迟到回调污染新状态。
>
> 如果还没读过入门术语图解，可先看 [核心概念与入门导读](concepts.md)。公共类型与方法签名详见 [Core API 参考](core_api.md)，ROS 2 话题/服务/动作契约详见 [ROS 2 接口与集成设计](ros2_interface.md)。

---

## 1. 整体分层架构与依赖边界

Python 发行包与 ROS 工作区共用同一个 C++ 核心。普通 C++ 应用可以直接链接核心，Python 通过原生扩展访问核心。需要 ROS 2 时再构建四个工作区包。

```mermaid
flowchart LR
    subgraph App["应用与示例层 (C++17 / ROS 2 Jazzy)"]
        EX["easy_sm_examples<br/>NavigateToPoseState / PatrolMachine / Nav2StubServer"]
    end

    subgraph Adapter["ROS 2 适配与接口层"]
        ROS["easy_sm_ros (C++14 风格 API, C++17 编译)<br/>RosNodeInterfaces / RosClock / RosLogger<br/>RosActionState / RosServiceState / RosStateMachineBridge / SmNode"]
        MSGS["easy_sm_msgs (纯 IDL, 零 C++)<br/>4 msg / 4 srv / 1 action"]
    end

    subgraph Core["纯核心引擎层 (严格 C++14, 零 ROS 依赖)"]
        CORE["easy_sm_core (easy_sm::core)<br/>StateMachine / StateMachineBuilder / EventQueueCore<br/>Blackboard / CancelToken / TaskRegistry / Visualizer"]
    end

    PY["easy_sm_python<br/>Python 接口 + 原生绑定"] --> CORE
    CPP["普通 C++14 应用"] --> CORE
    EX --> ROS
    EX --> MSGS
    EX --> CORE
    ROS --> MSGS
    ROS --> CORE
```

### 依赖隔离原则

Python 绑定使用独立的 CMake 入口。安装匹配的 wheel 时已包含核心，不需要单独构建下面的 ROS 工作区。方法映射见 [Python 如何调用核心](core_api.md#从-python-使用核心)。

| 包名 | 构建类型 | C++ 标准 | 允许依赖 | 禁止跨越边界的类型/行为 |
|---|---|---|---|---|
| `easy_sm_core` | `cmake` | 严格 `cxx_std_14`（关闭扩展） | 仅 C++14 STL 与 `Threads::Threads`（测试仅依赖 `GTest`） | 严禁任何 ROS/`ament`/`rclcpp` 依赖，严禁 C++17 语法或 ABI 类型 |
| `easy_sm_msgs` | `ament_cmake` | Pure IDL | `builtin_interfaces`, `action_msgs`, `rosidl_default_generators` | 不包含任何 C++ 头文件或 `.cpp` 实现代码 |
| `easy_sm_ros` | `ament_cmake` | 源码保持 C++14 API 风格，链接 `rclcpp` 时按 C++17 编译 | `easy_sm_core`, `easy_sm_msgs`, `rclcpp`, `rclcpp_action`, `rclcpp_lifecycle`, `lifecycle_msgs`, `builtin_interfaces` | 公共头文件禁止向 `easy_sm_core` 边界泄露 C++17 STL ABI 类型，确保 C++14/C++17 混编二进制兼容 |
| `easy_sm_examples` | `ament_cmake` | C++17（`rclcpp` / `nav2_msgs`） | `easy_sm_core`, `easy_sm_msgs`, `easy_sm_ros`, `nav2_msgs`, `geometry_msgs` | 仅在示例业务层封装具体导航动作与巡检策略 |

---

## 2. 层次化状态机（HSM）与 LCA 转移语义

### 2.1 拓扑存储与活跃帧栈

`easy_sm_core` 在构建阶段将状态树编译为扁平哈希表 `std::unordered_map<StateId, StateNode>`，运行时仅维护一个从顶层状态到当前活跃叶子状态的帧栈 `std::vector<ActiveFrame> active_stack_`：

- **`StateNode`**：保存 `IState` 指针、`parent`、`is_composite`、`initial_child`、`history_mode`、`StateConfig`、按优先级降序稳定排序的 `outgoing_rules`、以及 `shallow_history` / `deep_history` 缓存。
- **`ActiveFrame`**：每个活跃层持有一个栈帧，包含 `state_id`、本机内递增的 `epoch`（`ExecutionEpoch`）、`cancel_source`（`CancelSource`，用于派生注入给状态的 `CancelToken`）、父子链式局部黑板 `local_bb`、`enter_time` 以及 `timeout_fired` 标记。
- **隐式根节点**：`builtin::kRootStateId`（`"root"`）是逻辑根节点，不压入 `active_stack_`；对外查询接口 `activeStatePath()` 会在运行中自动前置 `"root"`。

### 2.2 事件匹配与冒泡顺序

当 `dispatchNormalEvent` 分发普通事件时，严格按以下确定性优先级匹配规则：

1. **全局通配规则优先（`global_rules_`，`from == "*"`）**：无论事件本身的 `EventPriority` 如何，引擎总是先按规则 `priority` 降序检查 `global_rules_`（使用当前叶子帧构造 `StateContext`）。这样可确保如 `ev.estop` 等全局急停或安全联锁规则永远不会被子状态规则屏蔽或吞没。
2. **活跃栈自底向上冒泡**。若全局规则未命中或守卫返回 `false`，用户投递的事件从叶子帧开始，引擎自动生成的超时、成功或失败事件从产生事件的帧开始。引擎逐级向顶层帧（`0`）冒泡，检查每个节点上按 `priority` 降序排列的 `outgoing_rules`。
3. **守卫与拦截器裁决**：
   - 若 `rule.guard(ctx, event)` 返回 `false`（或抛出异常——将被捕获、记录 `onError(InternalError)` 并视为 `false`），继续尝试同层或上层的下一条候选规则。Python 的守卫异常另由绑定层请求停机并重新抛出。
   - 一旦某条规则通过守卫，立即执行全部 `ITransitionInterceptor::beforeTransition(rule, ctx, event)`。若任意拦截器返回 `allow == false`（或抛出异常），**立即终止整个冒泡与匹配流程**，触发 `onTransitionRejected`，不再向祖先回溯。

### 2.3 三种转移语义与 LCA 计算

> **什么是 LCA（最小公共祖先）？** 简单说，就是“旧状态和新状态共同所在的最小那一层父文件夹”——转移时只需要把这一层**下面**的旧子状态依次退出、再进入新子状态，公共祖先本身不需要动。举个例子：`patrol/moving` 跳到兄弟状态 `patrol/inspecting` 时，共同祖先是 `patrol`，所以只退出 `moving`、进入 `inspecting`，`patrol` 全程保持活跃；而 `patrol/moving` 跳到 `charging` 时没有共同父状态，所以 `moving` 和 `patrol` 都要退出。

引擎通过比较当前活跃栈 `old_stack` 与展开后的目标完整路径 `new_path` 的最长公共前缀长度 `lcp = computeLcp(old_stack, new_path)`，精确确定最小公共祖先退出边界 `lca_idx`：

| 转移类型 | `lca_idx` 计算策略 | 生命周期与历史行为 |
|---|---|---|
| **`TransitionKind::Internal`** | 不退出、不进入任何状态 | 仅在匹配到规则的 `source_idx` 上下文执行 `rule.action`，发送 `onTransition(current_leaf -> current_leaf)`，不重置 `enter_time`、不取消 `CancelToken`、不更新历史缓存 |
| **`TransitionKind::External`** | `lca_idx = min(lcp, source_idx, target_ancestor_idx)`；若 `lca_idx == old_stack.size() && lca_idx == new_path.size() && lca_idx > 0`（如自转移 `A -> A`），则 `--lca_idx` | 强制退出源状态（含自转移），先写入历史，再从栈顶向下退出至 `lca_idx`，执行 `rule.action`，最后自 `lca_idx` 向下进入目标路径 |
| **`TransitionKind::Local`** | 若目标位于源复合状态子树内部（`has_source_idx` 且 `new_path[source_idx] == source_state` 且 `target_state` 出现在 `new_path[source_idx .. end]`），令 `lca_idx = max(lcp, source_idx + 1)`（若已精确停在目标叶子且 `lca_idx > source_idx + 1` 则减 1 仅重进叶子）；否则若 `target_state` 为 `old_stack` 中的活跃祖先（下标 `target_ancestor_idx`），令 `lca_idx = min(lcp, target_ancestor_idx + 1)`；否则退化为 `min(lcp, source_idx)`（全局规则取 `lcp`） | 源复合状态（或活跃目标祖先）作为公共祖先**保持活跃不退出、不重进**，其 `ExecutionEpoch`、`CancelToken` 与局部黑板持续有效，仅切换内部子状态 |

### 2.4 历史记录与展开（`None` / `Shallow` / `Deep`）

```mermaid
stateDiagram-v2
    [*] --> idle
    idle --> operational : ev.start
    state "operational [H*]" as operational {
        [*] --> patrol
        state "patrol [H*]" as patrol {
            [*] --> moving
            moving --> inspecting : ev.arrived
            inspecting --> moving : ev.next_wp
        }
        patrol --> recovery : kEventStateFailed
        recovery --> patrol : ev.retry
    }
    operational --> charging : ev.low_battery
    charging --> operational : ev.charged
```

- **退出前记录**。转移或 `stop()` 退出复合状态前，`recordHistories(lca_idx)` 按策略记录路径。`None` 不记录，`Shallow` 仅记录直接子状态，`Deep` 保存直到叶子的完整后缀。`reset()` 清空所有历史。
- **进入展开（`resolveEntryPath(target_id)`）**：
  1. 从 `target_id` 沿 `parent` 向上回溯至 `root` 并反转为前缀路径。
  2. 若末尾为复合状态，按以下顺序展开至叶子：
     - **实时活跃路径优先**：若该复合状态当前仍在 `active_stack_` 中（例如从内部子状态触发 `External` 转移指向其自身祖先，历史尚未写入缓存），直接从 `active_stack_` 提取当前正在活跃的子状态或深后缀。
     - **缓存历史**：`HistoryMode::Deep` 优先校验并展开 `deep_history`；`HistoryMode::Shallow` 校验并展开 `shallow_history`（仅直接子状态，再沿子状态自身策略继续向下展开）。
     - **默认入口**：`HistoryMode::None` 或无有效历史时展开 `initial_child`。

---

## 3. Run-to-Completion（RTC）并发与队列模型

> **什么是 RTC（运行至完成）？** 每条事件出队后，引擎会串行完整地跑完“匹配规则 → 退出旧状态 → 转移动作 → 进入新状态”这一整步，中间不会被另一条事件打断或递归重入。你的状态回调里哪怕立刻调用了 `postEvent`，新事件也只是乖乖排进队列等下一步处理，因此业务状态内部通常不需要为“回调重入”操心加锁。

### 3.1 锁层级与线程安全边界

`StateMachine` 将对外异步投递、外部快照查询与内部串行调度解耦为严格无环的锁层级：

| 锁成员 | 互斥类型 | 保护范围 | 并发规则 |
|---|---|---|---|
| `driver_mutex_` | `std::recursive_mutex` | `start()`、`stop()`、`reset()`、`tick()`、`processEvents()` | 串行化全部生命周期步进与状态转移，保障 RTC 语义 |
| `queue_mutex_`（`EventQueueCore`） | `std::mutex` | 4 个优先级队列桶、`active_epochs_`、`running_`、`wakeup_cb_` | **叶子锁**：不在持锁期间调用 `wakeup_cb_` 或结算 `PromiseReceipt` |
| `query_mutex_` | `std::mutex` | `published_running_`、`published_active_path_`、`published_preempting_`、`leaf_enter_time_` | **叶子锁**：`currentState()`、`activeStatePath()`、`timeInState()`、`availableEvents()`、`exportGraph()` 读取已发布的查询数据，不需要获取 `driver_mutex_` |
| `hooks_mutex_` | `std::mutex` | `observers_`、`interceptors_` 列表 | **叶子锁**：通知前先拷贝共享指针列表再解锁回调 |

### 3.2 重入安全保护（`LifecycleStepGuard`）

下面的重入规则适用于 C++ 核心在驱动步骤中执行的同步回调。Python 封装会拒绝递归驱动，见 [Python 线程和异常](python_api.md#线程和异常)。

- 回调中调用 `ctx.postEvent(...)` 或 `sm.postEvent(...)` **仅将元素放入队列**，绝不递归执行转移。
- 回调中重入 `stop()` 或 `reset()` 时，立即将 `running_` 设为 `false` 并记录 `deferred_stop_` / `deferred_reset_`，返回 `ErrorCode::Ok`；待最外层 `LifecycleStepGuard` 析构时统一执行栈清理并在释放 `driver_mutex_` 后结算所有挂起回执为 `ErrorCode::NotStarted`。
- 回调中重入 `start()` 返回 `ErrorCode::InternalError`；重入 `tick()` 或 `processEvents()` 为安全空操作（返回 `Ok` / `0`）。

### 3.3 双驱动模式与四级优先队列

- **混合周期驱动（`tick()`）**。计算距上次调用的时间增量 `dt`，先消费最多 64 个队列条目。正常更新阶段先从叶子向上检查驻留超时，再自顶向下调用各活跃帧的 `onUpdate(ctx, dt)`。每个报告 `Succeeded` 或 `Failed` 的帧独立投递带世代号的事件。若父状态先发生转移并退出子状态，子状态的旧世代事件在出队时失效。三类内置事件均不触发唤醒回调。超时事件入队成功后才标记 `timeout_fired` 并通知 `onTimeout`。队列满时触发 `onError`，后续周期可重新投递。最后再消费最多 64 个队列条目。
- **纯事件驱动（`processEvents(max_events)` + `WakeupCallback`）**：每次外部入队成功且释放 `queue_mutex_` 后立即触发 `wakeup_cb_()`，通知外部事件循环线程调用 `processEvents()`。
- **四级优先队列**按 `Low(0)`、`Normal(1)`、`High(2)`、`Critical(3)` 分 4 个 `std::deque<QueuedItem>` 存储，普通事件的入队阈值由 `max_event_queue_size` 控制。
  - 高优先级严格先于低优先级出队，同优先级严格 FIFO。
  - 普通事件（`Low`/`Normal`/`High`）满队时返回 `ErrorCode::QueueFull` 并触发 `onError`。
  - `EventPriority::Critical` 事件（或 `PreemptPolicy::ForceImmediate` 切换）满队时，从最低非空桶（`Low` -> `Normal` -> `High`）头部挤出最老元素，将其携带的 `PromiseReceipt` 结算为 `ErrorCode::QueueFull` 并上报 `onError`。若队列全为 `Critical`，新 `Critical` 仍会入队，此时队列长度可暂时超过配置值。机器未启动或执行世代失效等情况仍会拒绝投递。入队成功也不保证一定发生转移。

---

## 4. 两阶段协作式抢占协议与 `ExecutionEpoch`

> **为什么抢占要分两阶段？** 现实里的机器人往往不能“说切就切”——比如底盘正在高速移动、导航目标还没取消。因此引擎把切换拆成两步：**阶段一**先查能不能打断，再发取消信号并允许旧状态用几个 `tick()` 异步收尾（如减速停车、等 Nav2 取消确认）；**阶段二**等收尾完成或宽限期到达后，再原子地退出旧状态、作废旧 `epoch`（执行世代号码牌）并进入新状态。

```mermaid
sequenceDiagram
    participant Caller as 调用方 / ROS Bridge
    participant Queue as EventQueueCore
    participant Engine as StateMachine (driver_mutex_)
    participant State as 当前活跃状态 (IState)

    Caller->>Queue: switchTaskAsync(target, Graceful, params, reason)
    Queue-->>Caller: 返回 std::future<ErrorCode>
    Engine->>Queue: tryPopTop()
    Engine->>Engine: 检查 Interceptors -> RejectIfBusy -> isPreemptable(ctx)
    Engine->>State: cancel_source.cancel() + onPreemptRequested(ctx, reason)
    alt 全部帧返回 PreemptAck::Immediate
        Engine->>State: exitStackDownTo(lca_idx) -> onExit()
        Engine->>Engine: enterPathFrom(target_path, lca_idx) -> onEnter()
        Engine-->>Caller: 发布快照后在 driver_mutex_ 内无回调 settle(ErrorCode::Ok)
    else 至少一帧返回 PreemptAck::AsyncCleanup
        Engine->>Engine: 进入 PendingPreempt (isPreempting = true)
        Note over Queue,Engine: 抢占期间队列仅弹出 Critical 级事件
        loop 每次 tick()
            Engine->>State: onPreemptUpdate(ctx, dt)
        end
        alt 所有帧返回 CleanedUp/Failed 或 elapsed >= max(preempt_timeout)
            Engine->>State: exitStackDownTo(lca_idx) -> enterPathFrom(target_path)
            Engine-->>Caller: 发布快照后在 driver_mutex_ 内无回调 settle(ErrorCode::Ok)
        else 期间收到非 Internal Critical 事件或 ForceImmediate 切换
            Engine-->>Caller: 原挂起 future 结算为 ErrorCode::PreemptRejected
            Engine->>Queue: drainStaleSwitchesBefore(seq_cutoff) 结算更早非 Critical 切换为 PreemptRejected
            Engine->>Engine: 立即强切到紧急目标状态
        end
    end
```

### 阶段一：合法性检查与协作请求

1. 在 `switchTask` / `switchTaskAsync` 路径中（除 `PreemptPolicy::ForceImmediate` 外），`RejectIfBusy` 会先在入队阶段（`enqueueSwitchTask`）检查 `is_preempting_`（若已处于异步抢占则直接返回 `ErrorCode::PreemptRejected`），随后在 `dispatchSwitchTask` 调度阶段依次校验 `ITransitionInterceptor`、`RejectIfBusy`（若正在抢占 `pending_preempt_.active` 或上次 `onUpdate` 结果 `last_update_result_` 为 `UpdateResult::Running` 则拒绝）以及 `[active_stack_.size()-1 .. lca_idx]` 上每帧的 `isPreemptable(ctx)`；而普通事件转移（`dispatchNormalEvent`）仅评估 `rule.guard` 与 `ITransitionInterceptor`，不校验 `RejectIfBusy` 或 `isPreemptable(ctx)`。任何一步失败均在**触发取消信号前**安全拒绝。
2. 通过校验后，触发所有待退出帧的 `CancelSource::cancel()`，使持有 `CancelToken` 的工作线程或 `onCancel` 回调立即感知取消。
3. 除非为强制模式（`ForceImmediate`、普通 `Critical` 事件或状态内置 `Succeeded`/`Failed`/`Timeout` 事件），对每帧调用 `onPreemptRequested(ctx, reason)`：
   - 全部返回 `PreemptAck::Immediate` 时，直接进入阶段二完成切换。
   - 若存在返回 `PreemptAck::AsyncCleanup` 的帧，引擎进入非阻塞 `PendingPreempt` 微阶段（`isPreempting() == true`），记录最大宽限超时 `max_timeout = max(config.preempt_timeout)`。在此期间，普通 `onUpdate` 暂停，`processEventsInternal` 以 `critical_only = pending_preempt_.active` 调用 `tryPopTop`，仅弹出 `EventPriority::Critical` 优先级事件，所有非 `Critical` 优先级事件（`Low` / `Normal` / `High`，包括以 `EventPriority::High` 入队的 `Graceful` `switchTask`）均暂留队列；`tick()` 持续调用 `onPreemptUpdate(ctx, dt)` 推进清理直至全部就绪或超时（超时触发 `onTimeout` 通知后强行退出）。
4. **紧急覆盖保证**。`PreemptPolicy::ForceImmediate` 或非内部的 `EventPriority::Critical` 转移会终止正在进行的异步清理。新转移只能保留尚未取消的公共祖先，因此取新旧 `lca_idx` 中的较小值。`drainStaleSwitchesBefore(seq_cutoff)` 清理更早入队的非 `Critical` 任务切换。原挂起请求与被清理请求的回执都结算为 `ErrorCode::PreemptRejected`。

### 阶段二：原子化切换与双重 `ExecutionEpoch` 防串扰

- **阶段二顺序**：`recordHistories(lca_idx)` -> 自底向上 `exitStackDownTo(lca_idx)`（先从 `active_epochs_` 注销 `epoch` 并触发 `CancelSource::cancel()`，再执行 `onExit` 与 `onStateExit`）-> `rule.action` -> `onTransition` -> 自顶向下 `enterPathFrom(target_path, lca_idx)`（分配新单调 `ExecutionEpoch`、按 `isolate_local_blackboard` 派生子黑板、注册 `epoch`、调用 `onEnter` 与 `onStateEnter`）-> `publishSnapshot()` 发布查询快照 -> 在 `driver_mutex_` 内调用 `receipt->settle(ErrorCode::Ok)`（仅执行幂等 `std::promise::set_value`，不调用任何用户回调；仅 `stop()`/`reset()`/`LifecycleStepGuard` 中止回执在释放 `driver_mutex_` 后通过 `settleReceipts` 结算为 `ErrorCode::NotStarted`，而入队拒绝与挤出回执在释放 `queue_mutex_` 后于 `enqueueAndFinalize` 中结算）。
- **双重 `ExecutionEpoch` 校验**：状态进入时在当前机器内分配 `uint64_t` 世代号（从 1 递增，不同机器可使用相同编号）。异步任务或 ROS Action/Service 回调通过 `ctx.postEventIfCurrent(epoch, event)` 投递结果时：
  1. **入队第一重核验**：持有 `queue_mutex_` 检查 `epoch` 是否仍在 `active_epochs_` 中，若状态已退出则直接返回 `false`。
  2. **出队第二重核验**：即使入队时状态仍活跃，但在 `processEventsInternal` 出队瞬间之前状态已被抢占退出，引擎出队时再次校验 `isEpochActive(item.required_epoch)`，若已失效则静默丢弃，避免旧任务结果引起新一轮状态转移。
