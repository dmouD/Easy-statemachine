# 扩展开发与实战指南

[文档首页](index.md) · [核心概念](concepts.md) · [C++ 教程](cpp_tutorial.md) · [ROS 2 教程](ros2_tutorial.md) · [接口索引](api.md)

本页适合**已经跑通入门教程、准备写自己真实业务状态**的开发者：帮你选对状态基类、用好黑板作用域、安全接入后台线程和外部 ROS 2 Action/Service，以及按需扩展工厂、拦截器和图导出器。以下 C++ 片段展示扩展点，集成时需要提供应用自己的驱动和配置解析逻辑。

> 还不熟悉核心术语的读者建议先看 [核心概念与入门导读](concepts.md)。核心类型定义参见 [Core API 参考](core_api.md)，ROS 2 适配接口参见 [ROS 2 接口与集成设计](ros2_interface.md)。

---

## 1. 任务编写范式选型

刚写 C++ 状态时最常见的问题是“该用 Lambda 还是写一个类？”按下面这张场景表挑就行：

| 范式 | 适用场景 | 优点 | 注意事项 |
|---|---|---|---|
| `LambdaState`（`builder.addLambdaState`） | 轻量瞬时状态、初始化/等待状态、原型验证 | 无需定义新类，流式绑定 `onEnter` / `onUpdate` / `onExit` / `preemptable` | `preemptable` 既支持固定开关 `preemptable(false)`，也支持动态判断 `preemptable([](const StateContext&){ ... })`；复杂异步句柄不建议塞进多个 Lambda 捕获 |
| `StateBase` 子类（`builder.addState`） | 具备成员变量、内部状态机逻辑或自定义两阶段抢占清理的任务 | 生命周期方法结构清晰，可覆写 `isPreemptable` / `onPreemptRequested` / `onPreemptUpdate` | 同一状态对象会被反复重入，须在 `onEnter` 重置本轮临时变量、在 `onExit` 释放资源 |
| `CompositeState`（`builder.addCompositeState` 或子类） | 任务组（如 `operational`、`patrol`），需统一挂载公共父转移规则或历史恢复 | 子状态自动继承父状态挂载的转移边（冒泡机制），支持 `HistoryMode::Shallow` / `Deep` | `initialChild()` 必须归属于当前复合状态，否则 `validate()` 返回 `InvalidHierarchy` |
| `RosActionState<ActionT>` / `RosServiceState<SrvT>` | 对接 Nav2 等外部 ROS 2 Action / Service 的异步任务 | 自动处理 `ExecutionEpoch` 防串扰、弱引用防悬空；前者额外内置 `CancelToken` 与 `async_cancel_goal` 取消，后者内置超时 `remove_pending_request` 清理 | 务必使用 `std::make_shared` 构造，且在异步结果回调中使用 `ctx.postEventIfCurrent(ctx.epoch(), ...)` |

---

## 2. 作用域 `Blackboard` 最佳实践

1. **区分全局根黑板与状态局部黑板**：
   - 跨任务共享的状态量（如 `battery_pct`、`waypoint_idx`、`estop_latched`）使用 `ctx.blackboard().set<T>(...)` 或 `ctx.localBlackboard().setGlobal<T>(...)` 写入根黑板。
   - 任务私有或子任务链共享的临时变量使用 `ctx.localBlackboard().set<T>(...)`。当 `StateConfig::isolate_local_blackboard == true`（默认值）时，每次进入状态自动创建子作用域并在退出时销毁，确保多次重入互不污染。
   - 需要同组兄弟状态共享父级局部参数时，将子状态的 `StateConfig::isolate_local_blackboard` 设为 `false`，或直接写入父复合状态的 `localBlackboard()`。
2. **读取接口选择**：
   - 在 `onUpdate` 等高频路径优先使用 `tryGet<T>(key, out)` 或 `getOr<T>(key, default_val)`（零异常开销）。
   - 仅对缺失即属致命契约违背的字段使用 `get<T>(key)`。
3. **注册自定义类型序列化器**：
   - 为自定义结构体注册调试转换器，即可在 `Blackboard::dumpSummary()` 与 ROS 服务 `~/get_status` 的 `blackboard_summary` 中可读显示：

```cpp
struct Waypoint2D {
  double x;
  double y;
};

easy_sm::core::Blackboard::registerSerializer<Waypoint2D>(
    [] (const Waypoint2D& wp) {
      return "(" + std::to_string(wp.x) + "," + std::to_string(wp.y) + ")";
    });
```

4. **遮蔽与订阅注意事项**：
   - 子作用域写入同名键（即使类型不同）会遮蔽父作用域同名键，`hasType<ParentT>(key)` 将返回 `false`。
   - `Blackboard::subscribe(key, cb)` 仅监听当前黑板节点上的 `set` 写入，子黑板订阅无法捕获父黑板或 `setGlobal` 直接写入根黑板的变更。

---

## 3. 异步回调防串扰与协作式抢占模式

在状态里启动后台线程或第三方 SDK 回调时，一定要记住三步套路：

1. **进门时抄一份上下文和号码牌**：把 `ctx` 按值拷贝，并记下 `enter_epoch = ctx.epoch()`，异步完成时用 `cb_ctx.postEventIfCurrent(enter_epoch, ...)` 投递结果——万一中途已经切去别的状态，旧结果会被引擎自动扔掉。
2. **绑好取消信号**：通过 `ctx.cancelToken().onCancel(...)` 通知底层硬件立刻停下。
3. **需要多帧停稳就返回 `AsyncCleanup`**：重写 `onPreemptRequested` 返回 `PreemptAck::AsyncCleanup`，再在 `onPreemptUpdate` 里每轮 `tick()` 检查是否停稳（由 `StateConfig::preempt_timeout` 兜底，不会无限卡死）。

[执行世代](core_api.md#statecontext)用于识别一次进入状态的过程，[取消信号](core_api.md#canceltoken)用于请求工作线程停止。下面的示例中，`startAsyncJob`、`requestDriverStop` 和 `isDriverStopped` 是应用需要实现的占位函数。

```cpp
class AsyncWorkerState : public easy_sm::core::StateBase {
 public:
  explicit AsyncWorkerState(easy_sm::core::StateId id)
      : StateBase(std::move(id)) {}

  void onEnter(easy_sm::core::StateContext& ctx) override {
    const easy_sm::core::ExecutionEpoch enter_epoch = ctx.epoch();
    easy_sm::core::StateContext cb_ctx = ctx;  // 按值安全拷贝上下文
    easy_sm::core::CancelToken token = ctx.cancelToken();

    // 将 cancel_token 绑定到底层驱动中断接口
    token.onCancel([this] () { requestDriverStop(); });

    startAsyncJob([cb_ctx, enter_epoch, token] (bool ok) mutable {
      if (token.isCancelled()) {
        return;
      }
      // 双重世代核验：仅当本次进入仍处于活跃栈时才允许事件入队并调度
      cb_ctx.postEventIfCurrent(
          enter_epoch,
          ok ? easy_sm::core::builtin::kEventStateSucceeded
             : easy_sm::core::builtin::kEventStateFailed);
    });
  }

  easy_sm::core::PreemptAck onPreemptRequested(
      easy_sm::core::StateContext&,
      const std::string&) override {
    // 若硬件需要多个 tick 完成安全减速收尾，返回 AsyncCleanup
    return easy_sm::core::PreemptAck::AsyncCleanup;
  }

  easy_sm::core::PreemptCleanupStatus onPreemptUpdate(
      easy_sm::core::StateContext&,
      easy_sm::core::Duration) override {
    return isDriverStopped()
               ? easy_sm::core::PreemptCleanupStatus::CleanedUp
               : easy_sm::core::PreemptCleanupStatus::InProgress;
  }

 private:
  void requestDriverStop() {}
  bool isDriverStopped() const { return true; }
  template <typename Fn>
  void startAsyncJob(Fn&&) {}
};
```

配合 `StateConfig(Duration::zero(), std::chrono::seconds(3))` 注册该状态即可为异步收尾设定 3 秒宽限超时。

---

## 4. 自定义 ROS Action / Service 状态与 `NavigateToPoseState` 剖析

### 4.1 `NavigateToPoseState` 实现要点（`easy_sm_examples`）

`easy_sm_examples/include/easy_sm_examples/patrol_states.hpp` 中的 `NavigateToPoseState` 演示了如何基于 `RosActionState<nav2_msgs::action::NavigateToPose>` 接入真实 Nav2 栈：

1. **回调组独立性**：构造函数在未传入自定义 `CallbackGroup` 时，通过 `nodeInterfaces().node_base->create_callback_group(rclcpp::CallbackGroupType::Reentrant)` 创建独立可重入回调组，避免动作反馈/结果回调与桥接器 `tick_timer_` 互相阻塞。
2. **目标构造（`buildGoal`）**：从 `ctx.blackboard()` 读取 `waypoint_idx` 并写回当前航点标签 `active_waypoint_label` 与发送状态 `last_nav_status = "sending"`，使用 `rosClock()->now()` 填充 `PoseStamped` 时间戳（自动适配仿真时间）。
3. **反馈与结果校验（`onFeedback` / `onResult`）**：
   - `onFeedback` 将 `feedback->distance_remaining` 实时同步到根黑板 `distance_remaining`。
   - `onResult` 在 ROS 2 Jazzy 下**同时校验** `result.code == rclcpp_action::ResultCode::SUCCEEDED` 与 `result.result->error_code == NavigateToPose::Result::NONE`，随后使用 `ctx.postEventIfCurrent(ctx.epoch(), builtin::kEventStateSucceeded)`（失败/取消时投递 `kEventStateFailed`）实现世代隔离。
4. **失败钩子覆写**：覆写 `onServerUnavailable` 与 `onGoalRejected` 更新遥测计数并委托基类 `BaseState::onServerUnavailable(ctx)` / `BaseState::onGoalRejected(ctx)` 触发故障转移。

### 4.2 自定义 `RosServiceState<SrvT>` 模式

写自己的外部服务状态只需实现两件事：`buildRequest(ctx)` 填请求体、`onResponse(ctx, response)` 解析业务结果并用 `ctx.postEventIfCurrent(ctx.epoch(), ...)` 投递完成/失败事件。继承 [RosServiceState](ros2_interface.md#rosservicestate) 时需要特别留意两种超时路径：

- 在构造函数指定合理的 `request_timeout`（例如 `std::chrono::seconds(2)`），超时后框架自动调用 `client_->remove_pending_request(req_id)`、触发 `onTimeout(ctx)` 并返回 `UpdateResult::Failed`。因此建图时请用 **`onFail`** 规则处理请求超时；只有状态自身的 `StateConfig::timeout` 才走 `onTimeout` 转移规则。
- 默认 `onResponse` 只判断 `response` 指针是否非空；如果服务通过 `response->success` 等字段表达业务成败，一定要覆写 `onResponse`。

---

## 5. 扩展引擎接口：工厂、配置加载、钩子与图导出

代码里直接硬编码状态图时，以下四个扩展点都可以先不管；当项目需要**配置文件驱动、统一审计埋点、全局安全门禁或自定义画图格式**时再按需接入：

### 5.1 动态任务注册表与配置加载器（`TaskRegistry` & `IConfigLoader`）

利用 `TaskRegistry` 与 `IConfigLoader`，可从 YAML/JSON 配置文件动态构建状态机而无需修改 `easy_sm_core`：

```cpp
class YamlConfigLoader : public easy_sm::core::IConfigLoader {
 public:
  easy_sm::core::ErrorCode loadInto(
      const std::string& source_path,
      const easy_sm::core::TaskRegistry& registry,
      easy_sm::core::StateMachineBuilder& builder) const override {
    // 1. 解析外部配置文件（YAML/JSON）获得状态节点列表、父子关系与初始参数
    // 2. 使用 registry.instantiate(type_name, state_id, init_params) 实例化状态
    // 3. 调用 builder.addState / addCompositeState / addTransition / setInitialState
    (void)source_path;
    (void)registry;
    (void)builder;
    return easy_sm::core::ErrorCode::Ok;
  }
};
```

`TaskRegistry::registerStateType<MyState>("my_state")` 会自动探测 `(StateId, Blackboard)`、`(StateId)` 或 `()` 构造函数；对于需要注入 `RosNodeInterfaces` 的 ROS 状态，可实现自定义 `IStateFactory` 子类并通过 `registry.registerFactory(...)` 注册。

### 5.2 观测钩子（`IStateMachineObserver`）与拦截器（`ITransitionInterceptor`）

- **观测钩子**：实现 `IStateMachineObserver` 并通过 `builder.addObserver(...)` 或 `sm->addObserver(...)` 挂载，用于采集指标、记录黑盒审计日志或转发状态事件（注意：`onError` 必须线程安全）。
- **前置安全联锁拦截器**：实现 `ITransitionInterceptor::beforeTransition(rule, ctx, event)`，例如当急停安全门未关闭时返回 `InterceptDecision{false, "door_open"}`，可以拒绝这次转移并触发 `onTransitionRejected`。`ForceImmediate` 直接切换会跳过拦截器。

### 5.3 自定义图导出器（`IGraphExporter`）

除内置的 `MermaidExporter`（输出 `stateDiagram-v2`）与 `DotExporter`（输出 Graphviz DOT）外，继承 `IGraphExporter::exportGraph(const GraphSnapshot& snapshot)` 即可渲染 PlantUML、JSON 拓扑或前端可视化数据结构。

---

## 6. `easy_sm_examples` 巡检示例与自检指南

[模拟巡检教程](ros2_tutorial.md#模拟巡检)给出了构建和启动命令。下面的图展示 `buildPatrolStateMachine` 的主要规则。`ev.estop` 的 `100` 对应同一事件的规则匹配优先级。通过 [PostEvent](ros2_interface.md#postevent) 将事件投递到 `Critical` 队列时，字段 `priority` 应填 `3`。

```mermaid
stateDiagram-v2
    [*] --> idle
    state "operational [H*]" as operational {
        [*] --> patrol
        state "operational/patrol [H*]" as patrol {
            [*] --> moving
            state "operational/patrol/moving" as moving
            state "operational/patrol/inspecting" as inspecting
            moving --> inspecting : kEventStateSucceeded (onDone)
            inspecting --> moving : kEventStateSucceeded (onDone)
        }
        state "operational/recovery" as recovery
        moving --> recovery : kEventStateFailed / kEventStateTimeout
        recovery --> moving : kEventStateSucceeded (onDone)
    }
    idle --> moving : ev.start_patrol
    recovery --> idle : kEventStateFailed (onFail)
    operational --> charging : ev.low_battery
    charging --> operational : ev.charged ([H*])
    state "GLOBAL (*)" as __global__
    __global__ --> estop : ev.estop (rule priority 100)
    estop --> idle : ev.reset
```

### 可执行程序与 Launch 说明

| 目标 | 类型 | 关键参数 / CLI | 用途 |
|---|---|---|---|
| `patrol_self_check` | 可执行程序 | 无参数直接运行 | 执行 6 阶段全链路自动化自检（1. 服务端不可用回退、2. Nav2 航点反馈与成功、3. `HistoryMode::Deep` 恢复、4. 低电量协作抢占取消目标、5. Abort 恢复重试、6. `EventPriority::Critical` 急停强切与过期回调世代隔离 / Bridge 与 Mermaid 校验） |
| `patrol_demo_node` | ROS 2 节点 | `use_nav2_stub` (`true`), `nav2_action_name` (`"navigate_to_pose"`), `self_check` (`false`), `auto_start_patrol` (`true`), `tick_rate_hz` (`20.0`)；支持 CLI `--self-check` | 运行巡检状态机并挂载 `RosStateMachineBridge` 暴露全套观测与控制接口 |
| `nav2_stub_server_node` | ROS 2 节点 | `action_name` (`"navigate_to_pose"`), `step_delay_ms` (`250`), `total_steps` (`5`) | 本地独立 `NavigateToPose` 动作桩服务器，模拟平滑距离递减反馈与可取消执行 |
| `patrol_demo.launch.py` | Launch 文件 | `nav2_action_name` (`"navigate_to_pose"`), `auto_start_patrol` (`"true"`) | 一键拉起 `nav2_stub_server_node` 与 `patrol_demo_node`（`use_nav2_stub:=False`） |

---

## 7. `AGENT.md` 编码规范摘要

在向本仓库提交新状态类、适配组件或测试用例时，必须遵守根目录 `AGENT.md` 规范：

1. **命名规范**：
   - 类名、结构体名、枚举名采用 **大驼峰命名法**（`UpperCamelCase`）。
   - 变量名、成员变量名采用 **蛇形命名法**（`snake_case`）。
   - 函数与成员方法保持既定 **小驼峰命名法**（`lowerCamelCase`）。
2. **中文注释规范**：
   - 为所有函数、类成员与局部变量编写清楚的 **中文注释** 标明作用。
   - 所有注释结尾 **不得带有英文句号 `.` 或中文句号 `。`**。
3. **C++14 核心库约束**：
   - 修改 `easy_sm_core` 时严禁引入任何 ROS 依赖或 C++17+ 语法/标准库特性，并需通过 `g++ -std=c++14 -Wall -Wextra -Werror` 检查。
