# 接口索引

[文档首页](index.md) · [Python](#python) · [C++](#c-核心) · [ROS 2](#ros-2) · [排查常见问题](how_to.md)

## 按操作对照

同一行表示相近的使用场景。三个入口的启动方式、返回值和执行时机可能不同。

| 操作 | Python | C++ 核心 | ROS 2 节点 |
|---|---|---|---|
| 声明状态与规则 | [Machine.on](python_api.md#machineon) | [StateMachineBuilder](core_api.md#statemachinebuilder) | [构建后传给桥接器](ros2_tutorial.md#接入自己的节点) |
| 只投递事件 | [post](python_api.md#machinepost) | [postEvent](core_api.md#事件与驱动) | [PostEvent](ros2_interface.md#postevent) |
| 处理一批事件 | [process_events](python_api.md#machineprocess_events) | [processEvents](core_api.md#事件与驱动) | 默认由定时器驱动 |
| 运行一次周期更新 | [tick](python_api.md#machinetick) | [tick](core_api.md#事件与驱动) | [tick_rate_hz](ros2_interface.md#bridgeoptions) |
| 直接请求切换任务 | [switch](python_api.md#machineswitch) / [force](python_api.md#machineforce) | [switchTask](core_api.md#任务切换与回执) / [switchTaskAsync](core_api.md#switchtaskasync) | [SwitchTask](ros2_interface.md#switchtask) |
| 查询当前状态 | [status](python_api.md#machinestatus) | [currentState / activeStatePath](core_api.md#状态查询与导出) | [GetStatus](ros2_interface.md#getstatus) |
| 订阅转移判定 | [observe](python_api.md#machineobserve) | [IStateMachineObserver](core_api.md#hooks) | [TransitionEvent](ros2_interface.md#transitionevent) |
| 查看拓扑 | [graph](python_api.md#machinegraph) | [exportGraph](core_api.md#graphsnapshot) | [ListStates](ros2_interface.md#liststates) |

**返回值的区别**　Python `send()` 返回处理后的叶子名称。C++ `postEvent()` 的 `Ok` 和 ROS 2 `PostEvent.accepted` 表示成功入队。C++ `switchTaskAsync()` 的回执与 ROS 2 `SwitchTask` 的响应反映切换结果。等待任务本身结束时，请查看 [ExecuteTask 的结束条件](ros2_interface.md#executetask)。

## Python

`python -m pip install easy-statemachine` 安装发行包，`from easy_sm import Machine` 导入入口类。以下九个名称由 `easy_sm` 直接导出。

| 类型或函数 | 用途 |
|---|---|
| [Machine](python_api.md#machine) | 声明状态图、投递事件、驱动与查询 |
| [Context](python_api.md#context) | 读取同步回调的事件参数、共享数据和当前路径 |
| [ActionContext](python_api.md#actioncontext) | 后台动作的输入、尝试次数与取消信号 |
| [ActionResult](python_api.md#actionresult) | 动作的最终返回值、异常与超时标志 |
| [Status](python_api.md#status) | 当前状态、路径、驻留时间与候选事件的只读快照 |
| [Transition](python_api.md#transition) | 记录一次转移是否被接受及其原因 |
| [Task](python_api.md#task) | 描述一个候选任务的耗时、距离与收益 |
| [choose_task](python_api.md#choose_task) | 按剩余时间选择下一个事件 |
| [replay_trace](python_api.md#replay_trace) | 从 JSON Lines 逐条读取转移记录 |

### Machine 成员

- 定义行为用 [on](python_api.md#machineon)、[enter](python_api.md#machineenter)、[update](python_api.md#machineupdate)、[exit](python_api.md#machineexit)。
- 控制运行用 [start](python_api.md#machinestart)、[send](python_api.md#machinesend)、[post](python_api.md#machinepost)、[process_events](python_api.md#machineprocess_events)、[tick](python_api.md#machinetick)、[switch](python_api.md#machineswitch)、[force](python_api.md#machineforce)、[stop](python_api.md#machinestop)、[reset](python_api.md#machinereset)。
- 配置后台工作用 [action](python_api.md#machineaction)、[timeout](python_api.md#machinetimeout)，由 [action_result](python_api.md#machineaction_result) 读取结果。
- 状态查询与调试用 [running / state / path / data](python_api.md#状态与数据)、[status](python_api.md#machinestatus)、[graph](python_api.md#machinegraph)、[observe](python_api.md#machineobserve)、[trace](python_api.md#machinetrace)、[save_trace](python_api.md#machinesave_trace)。

## C++ 核心

常用头文件为 `<easy_sm/core/builder.hpp>`，命名空间为 `easy_sm::core`。在 [CMake 集成指南](core_api.md#普通-c-项目接入)查看链接目标，在[头文件索引](core_api.md#头文件索引)查看公开声明与源文件。

| 模块 | 接口 |
|---|---|
| 构造与校验 | [StateMachineBuilder](core_api.md#statemachinebuilder) · [validate 与 build](core_api.md#构建与校验) |
| 运行与观测 | [StateMachineOptions / StateMachine](core_api.md#statemachine) · [启动与停止](core_api.md#启动与停止) · [事件与驱动](core_api.md#事件与驱动) |
| 状态实现 | [IState / StateBase / CompositeState](core_api.md#state) · [LambdaState](core_api.md#lambdastate) · [StateContext](core_api.md#statecontext) |
| 规则与数据 | [Event](core_api.md#event) · [TransitionRule](core_api.md#transitionrule) · [StateConfig](core_api.md#时间配置) · [Blackboard](core_api.md#blackboard) |
| 异步与依赖注入 | [CancelToken](core_api.md#canceltoken) · [IClock](core_api.md#clock) · [ILogger](core_api.md#logger) |
| 扩展与导出 | [观察者与拦截器](core_api.md#hooks) · [TaskRegistry](core_api.md#taskregistry) · [GraphSnapshot 与导出器](core_api.md#graphsnapshot) |
| 常量与错误 | [类型和枚举](core_api.md#types) · [ErrorCode](core_api.md#错误码速查) |

## ROS 2

`easy_sm_msgs` 定义通信类型，`easy_sm_ros` 提供 C++ 适配器。下表中的 `~/` 表示节点的私有名称前缀。[默认端点与 QoS](ros2_interface.md#端点速查)按独立节点 `/easy_sm_node` 举例。

| 类别 | 接口 |
|---|---|
| 话题 | [~/status](ros2_interface.md#statemachinestatus) · [~/transitions](ros2_interface.md#transitionevent) |
| 嵌套消息 | [StateInfo](ros2_interface.md#stateinfo) · [KeyValue](ros2_interface.md#keyvalue) |
| 服务 | [PostEvent](ros2_interface.md#postevent) · [SwitchTask](ros2_interface.md#switchtask) · [GetStatus](ros2_interface.md#getstatus) · [ListStates](ros2_interface.md#liststates) |
| 动作 | [ExecuteTask](ros2_interface.md#executetask) · [错误码](ros2_interface.md#错误码) |
| 节点与运行配置 | [SmNode](ros2_interface.md#smnode) · [RosStateMachineBridge](ros2_interface.md#rosstatemachinebridge) · [BridgeOptions](ros2_interface.md#bridgeoptions) · [LifecycleNode](ros2_interface.md#lifecyclenode) |
| 自定义状态 | [RosStateBase](ros2_interface.md#rosstatebase) · [RosActionState](ros2_interface.md#rosactionstate) · [RosServiceState](ros2_interface.md#rosservicestate) |
| 底层适配 | [RosNodeInterfaces](ros2_interface.md#rosnodeinterfaces) · [RosClock](ros2_interface.md#rosclock) · [RosLogger](ros2_interface.md#roslogger) |
