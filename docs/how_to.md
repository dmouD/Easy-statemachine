# 常见任务与排错

[文档首页](index.md) · [核心概念](concepts.md) · [按接口名查找](api.md) · [Python 示例](python_tutorial.md) · [C++ 示例](cpp_tutorial.md) · [ROS 2 示例](ros2_tutorial.md)

本页按“开发时经常卡住的问题”组织，帮你在 Python、C++ 和 ROS 2 里快速选对方法、理清语义并定位常见错误。

## 选择驱动方式

先把“投递事件”和“驱动状态机”分开理解：**投递只是把事件放进信箱，驱动才是拆信执行状态跳转**。具体选哪种驱动方式，取决于状态里有没有必须定期执行的工作（周期检查、超时、后台动作重试、异步抢占清理）。

| 需求 | Python | C++ | 需要留意 |
|---|---|---|---|
| 在主线程发一个事件并马上看到结果 | `sm.send("start")` | `postEvent("start")` 后调用 `processEvents()` | 这一批还可能顺带处理队列中早先排队的事件；不会运行 `update` 或检查超时 |
| 在工作线程 / 回调里只投递，不立刻切状态 | `sm.post("ready")`（回调内用 `ctx.post`） | `postEvent("ready")`（回调内用 `ctx.postEvent`） | 先在驱动线程启动机器，再由驱动线程统一消费，避免多线程抢锁 |
| 已有固定频率控制循环，或用到了 `update` / 超时 / 后台动作 / 异步清理 | `sm.tick()` | `sm->tick()` | 调用频率决定了多久检查一次超时、后台动作结果和异步清理进度 |
| 使用 ROS 2 桥接器 | 通过 ROS 客户端调用服务或动作 | [BridgeOptions](ros2_interface.md#bridgeoptions) | 默认 20 Hz 墙钟定时器自动驱动；设为 `0.0` 时改由应用自己驱动核心 |

以下程序展示“只入队”与“真正消费”之间的区别：

```python
from easy_sm import Machine

sm = Machine("idle", {"idle": {"start": "running"}})
sm.start()
sm.post("start")
print(sm.state)
print(sm.process_events())
sm.stop()
```

```text
idle
running
```

> **新手注意**：如果要在进入回调中触发下一个事件，用 Python 的 [`ctx.post()`](python_api.md#contextpost) 或 C++ 的 `ctx.postEvent()`。**不要**在同步回调里递归调用 `send`、`tick` 或 `start`。

## 数据放在哪里：参数、黑板与重置影响

刚上手时最容易踩的坑，是把“这次事件顺手带来的参数”当成了“一直保存在状态机里的全局数据”。记住三种数据容器的分工：

| 数据位置 | 适合放什么 | 生命周期 | 怎么读 / 写 |
|---|---|---|---|
| **事件参数（临时纸条）** | 只属于这一次触发的参数，如目标点、速度、操作员 | 仅在触发本次转移的守卫、退出、进入回调中可见；下次别的事件进来就没有了 | **Python**：`sm.send("go", target="A")` → `ctx.params["target"]`<br>**C++**：`Event::make(..., payload)` → `ctx.triggerEvent()->payload`<br>**ROS 2**：服务/动作 `params`（`KeyValue[]`）→ 同样从 `ctx.triggerEvent()->payload` 读 |
| **局部黑板（本状态草稿纸，仅 C++）** | 当前状态自己的计数、临时缓存，不希望污染别的任务 | 默认进入状态新建、离开状态自动销毁；查不到时会自动沿父状态往根黑板查找 | `ctx.localBlackboard().set<int>("count", 1)`<br>`ctx.localBlackboard().getOr<int>("count", 0)` |
| **共享数据 / 根黑板（全局白板）** | 跨状态长期共享的电量、航点序号、当前任务目标 | 整台状态机共享，**`stop()` 和 `reset()` 都不会自动清空它** | **Python**：`sm.data["battery"] = 85`（与 `ctx.data` 是同一个字典）<br>**C++**：`sm->blackboard()` / `ctx.blackboard()`<br>**ROS 2**：可通过 `~/get_status`（`include_blackboard: true`）查看根黑板摘要 |

**`stop()` 与 `reset()` 分别清什么、留什么？**

| 操作 | 活跃状态与事件队列 | 复合状态历史（`shallow` / `deep`） | 共享数据 `sm.data` / C++ 根黑板 | 已有状态图与规则 |
|---|---|---|---|---|
| `stop()` | 退出活跃状态并清空队列 | **保留**（下次重新进入复合状态可续传） | **保留** | 保留 |
| `reset()` | 退出活跃状态并清空队列 | **清空**（下次启动从头开始） | **保留**（想清空需手动调 `sm.data.clear()` 或 `sm->blackboard()->clearLocal()`） | 保留 |

> **两个常见踩坑点**：
>
> 1. **C++ 黑板存字符串请显式写 `set<std::string>`**：`bb->set("mode", "fast")` 会把字面量存成 `const char*`，后面用 `getOr<std::string>("mode", "")` 会因类型不匹配而读出默认值。统一写成 `bb->set<std::string>("mode", "fast")` 即可。
> 2. **ROS `params` 不会自动写进根黑板**：通过 `~/post_event`、`~/switch_task` 或 `~/execute_task` 传入的 `KeyValue[] params` 放在触发事件的 `payload` 里；如果希望后续多个状态共用，在目标状态的 `onEnter` 中把需要的值抄一份到 `ctx.blackboard()`。

## 按条件选择分支

当你希望“同一个事件在不同条件下跳去不同状态”（例如识别置信度够高就确认，不够高就重试），就需要**守卫（Guard）**。

可以把守卫理解成转移边上的“门卫”：事件来了以后，门卫只做**瞬间、只读**的是非检查（返回 `True` 放行，`False` 拦住并继续看下一条规则）。**不要在守卫里执行耗时操作或发硬件指令**。

写法口诀：**先注册带条件的规则，再在最后注册一条同组的无条件备用规则**。下面两台机器使用同一个事件 `sample`，分别拿到不同的置信度：

```python
from easy_sm import Machine

for confidence in (0.65, 0.94):
    sm = Machine("scan")
    sm.on("scan", "sample", "confirm", guard=lambda ctx: ctx.params["score"] >= 0.9)
    sm.on("scan", "sample", "retry")
    print(sm.send("sample", score=confidence))
    sm.stop()
```

```text
retry
confirm
```

- **同一层只选首个通过的规则**。如果希望这一层的条件都不满足时继续往上交给父状态处理，就**不要**在这一层写无条件备用规则。
- **全局规则 `"*"` 永远先于叶子状态匹配**。即使叶子状态也写了同名事件，只要全局规则的守卫通过，就会优先走全局规则（常用于急停）。
- **语义小差异**：Python 守卫必须返回 `bool`，抛出异常会触发停机并把异常抛给调用方；C++ 守卫抛出异常会被引擎捕获、记录 `onError(InternalError)` 并视为返回 `false`。参见 [Python 守卫](python_api.md#machineon) 和 [C++ 的可编译示例](core_api.md#守卫与动作)。

## 选择按事件流转还是直接切换任务

新手经常分不清：什么时候发事件，什么时候用 `switch` / `switchTask`，什么时候用 ROS 2 的 `ExecuteTask`？

| 你想做的事 | Python | C++ | ROS 2 | 语义要点 |
|---|---|---|---|---|
| **按画好的状态图流转** | `sm.send("go")` / `sm.post("go")` | `sm->postEvent("go")` | `~/post_event` | 最规范；只走已连好的边，经过守卫和父级冒泡 |
| **总控直接点名去某状态**（协作切换） | `sm.switch("charging")`（入队并立刻处理一批） | `sm->switchTask("charging", PreemptPolicy::Graceful)`（只入队） / `switchTaskAsync(...)` | `~/switch_task`（`preempt_policy: 1`，结算后响应） | 无需提前画边，目标须已注册；C++/ROS 会检查拦截器、`isPreemptable()` 并允许异步收尾；Python 仅按 `High` 优先级直接切换并向 `@sm.action` 发取消信号 |
| **紧急强行接管** | `sm.force("estop")`（入队并立刻处理一批） | `sm->switchTask("estop", PreemptPolicy::ForceImmediate)`（只入队） | `~/switch_task`（`preempt_policy: 2`，结算后响应） | 最高优先级（`Critical`，满队可挤出较低优先级事件）；C++/ROS 跳过拦截器、`isPreemptable()`、忙检查与异步收尾等待 |
| **忙就拒绝，别打断我** | —（可在守卫或业务层判断） | `PreemptPolicy::RejectIfBusy` | `~/switch_task`（`preempt_policy: 0`） | 当前状态正在抢占清理，或上次 `onUpdate` 返回 `Running` 时直接拒绝（`PreemptRejected`） |
| **点名执行并等任务干完** | 用 `switch` + 循环 `tick()` + `action_result()` | `switchTaskAsync` + 观察完成转移 | `~/execute_task`（Action） | 内部用 `Graceful` 切入目标，再持续跟踪进度直到目标经 `onDone` 退出（`SUCCEEDED`） |

> **C++ 进阶：三种转移类型（`TransitionKind`）一句话分清**
>
> - **`External`（外部转移，默认）**：正常跳走——先退出旧状态（`onExit`），再进入新状态（`onEnter`）；自己跳自己也会先退再进。同级兄弟子状态间切换（如 `moving → checking`）用默认的 `External` 本身就不会退出共同父状态。
> - **`Internal`（内部转移）**：**不退出也不重进状态**，只执行转移动作 `action`；适合在保持连接/计时的同时响应心跳或参数刷新。
> - **`Local`（局部转移）**：专用于**父状态与自身后代子状态之间转移**（如父状态直接指向内部子状态）时**保持父状态存活**，不触发父状态的 `onExit` / `onEnter`，父状态的局部黑板与世代号持续有效。

## 设置两种超时

把两种超时想象成点外卖：**骑手单次配送限 2 秒（失败可重派两次），但整张订单总预算只有 5 秒**。单次尝试的时限和整个状态的时限可以同时配置，互不冲突：

```python
import time
from easy_sm import Machine

sm = Machine("scan", {"scan": {"done": "confirm", "failed": "skip", "expired": "return"}})
sm.timeout("scan", 5, "expired")


@sm.action("scan", timeout=2, retries=2, retry_delay=0.05)
def capture(ctx):
    """用一次失败模拟相机暂时没有可用的画面"""
    if ctx.attempt == 1:
        raise TimeoutError("丢帧")
    return "frame-2"


try:
    while sm.tick() == "scan":
        time.sleep(0.01)
    result = sm.action_result("scan")
    print(sm.state, result.attempt if result else None)
finally:
    sm.stop()
```

```text
confirm 2
```

- [`action(timeout=2, retries=2)`](python_api.md#machineaction) 给**每次尝试**单独计时，`retries=2` 表示“首次执行 + 重试 2 次 = 最多跑 3 次”。函数正常返回（哪怕返回 `False` 或 `None`）都算成功；需要触发重试请**抛出异常**。
- [`sm.timeout("scan", 5, "expired")`](python_api.md#machinetimeout) 给**整个状态驻留期**设总预算（包含等待和重试间隔），每次进入只触发一次。**只有 `tick()` 才会检查时限**。示例中若走 `expired` 分支，动作可能还没来得及结算，`action_result("scan")` 可能为 `None`。
- 同步动作需要配合取消：为阻塞的 SDK 调用设置自己的超时，并在循环中检查 [`ctx.cancelled`](python_api.md#actioncontext) 或用 `ctx.cancel_event.wait(...)`。状态机无法强杀已经阻塞在内核态的线程。
- **C++ 与 ROS 2 容易混的三种超时**：
  1. C++ 核心 [`StateConfig::timeout`](core_api.md#时间配置)：限制整个状态的驻留时间，超时触发 **`builder.onTimeout(...)`**；
  2. ROS 2 [`RosServiceState`](ros2_interface.md#rosservicestate) 的 `request_timeout`：限制外部服务响应时间，超时返回 `UpdateResult::Failed`，要由 **`builder.onFail(...)`** 接住；
  3. ROS 2 [`ExecuteTask.timeout_sec`](ros2_interface.md#executetask)：只限制桥接器等待 Action 结果的时间，超时会中止 Action 但**不会自动替你切出原状态**，需要另行确认当前叶子状态。

## 隔离旧任务的结果

假设机器人离开 `scan` 后很快重新进入，新旧两次任务的状态名完全一样。如果后台回调只判断 `if sm.state == "scan"`，上一次任务迟到的结果就会误入新任务，导致刚进状态就被莫名切走。

底层通过 **执行世代**（`epoch`，每次进入状态领一张永不重复的新号码牌）解决串扰：旧号码牌发回来的事件会被引擎自动丢弃。

| 入口 | 正确做法 | 为什么不要反着做 |
|---|---|---|
| Python 后台动作 | 使用 [`@sm.action`](python_api.md#machineaction)，直接 `return` 结果或抛异常 | 驱动线程会按本次进入编号自动结算；不要让工作线程手工 `sm.post("done")` 绕过编号检查 |
| C++ 异步回调 | 进入状态时保存 `ctx.epoch()` 并按值复制 `StateContext`，回调时用 [`postEventIfCurrent`](core_api.md#statecontext) | 改用普通 `postEvent` 会跳过入队与出队的双重世代校验 |
| ROS 2 动作 / 服务客户端 | 继承 [RosActionState](ros2_interface.md#rosactionstate) 或 [RosServiceState](ros2_interface.md#rosservicestate)，覆写结果钩子时继续用 `ctx.postEventIfCurrent(ctx.epoch(), ...)` | 两者都内置弱引用防悬空与世代隔离；其中 `RosActionState` 还自动联动 `CancelToken` 取消目标，`RosServiceState` 在超时或退出时自动清理挂起请求 |

需要有序切换到指定任务并拿最终结果时，C++ 请用 [`switchTaskAsync`](core_api.md#任务切换与回执)。提交后不要在**唯一的驱动线程**里直接调用 `future.get()` 死等——应继续推进 `tick()`，并用 `future.wait_for(std::chrono::seconds(0))` 非阻塞检查回执是否就绪。

## 查看状态与转移

遇到“状态怎么跳到这儿了？”不要盲猜。Python 可以同时查看 **当前快照**（`status()`）和 **最近几次转移判定**（`trace`）。下面只保留最后两条判定，先投递一个未定义的事件，再触发一次守卫拒绝和一次通过：

```python
from easy_sm import Machine

sm = Machine("idle", trace_capacity=2)
sm.on("idle", "start", "running", guard=lambda ctx: ctx.params["ready"])
sm.send("unknown")
sm.send("start", ready=False)
sm.send("start", ready=True)
print(sm.status().state)
for record in sm.trace:
    print(record.event, record.accepted, record.state)
sm.stop()
```

```text
running
start False idle
start True running
```

完全没有匹配规则的 `unknown` 不会产生转移记录；只有命中了规则（无论通过还是被守卫拒绝）才会记入 `trace` 与 `observe`。若想把记录保存下来做赛后复盘，可用 [`save_trace`](python_api.md#machinesave_trace) 存成 `.jsonl` 文件，再用 [`replay_trace`](python_api.md#replay_trace) 按倍速回放（回放纯读日志，不会真的驱动机器人或调用动作函数）。

| 要看的内容 | Python | C++ | ROS 2 |
|---|---|---|---|
| 当前活跃路径 | `sm.path` / `sm.status().path` | `sm->activeStatePath()` | `~/status` 中的 `state.active_path` |
| 当前能响应哪些候选事件 | `sm.status().events` | `sm->availableEvents()` | `~/status` 中的 `available_events` |
| 每次实际转移与拒绝原因 | [@sm.observe](python_api.md#machineobserve) / `sm.trace` | [IStateMachineObserver](core_api.md#hooks) | [~/transitions](ros2_interface.md#transitionevent) |
| 导出状态流程图 | `sm.graph("mermaid")` / `sm.graph("dot")` | `sm->exportGraph(MermaidExporter{})` / `DotExporter{}` | [ListStates](ros2_interface.md#liststates) 的 `graph_format` 选 `mermaid` 或 `dot` |

## 事件没有改变状态

发了事件却纹丝不动？按下面 5 步从外到内逐项排查，99% 的问题两分钟内定位：

1. **确认查的是同一台机器 / 同一个 ROS 节点。** 通用演示节点默认前缀是 `/easy_sm_node/`，巡检示例是 `/patrol_demo_node/`。先在同一命名空间查询 [GetStatus](ros2_interface.md#getstatus)，确认 `running` 为 `true` 且叶子状态符合预期。
2. **确认事件真的进队列了（并且记住：入队成功 ≠ 已经切换）。** C++ 检查 `postEvent` 返回码是不是 `ErrorCode::Ok`，ROS 2 检查 `PostEvent` 响应的 `accepted` 与 `error_code`。遇到 `QueueFull` 先排查是不是回调里阻塞了，或者生产者远快于消费频率。
3. **确认有人在驱动它。** `post` 和 `postEvent` 只入队不消费！纯事件模式要调 `process_events()` / `processEvents()`；用了 `update`、超时或后台动作必须定期调 `tick()`。ROS 2 里如果把 `tick_rate_hz` 设成了 `0.0`，桥接器不会自动推进核心。
4. **确认规则能匹配且守卫通过。** 核对事件名大小写、当前活跃路径和全局规则。注意：`available_events` / `status().events` **只列出候选事件名，不会提前执行守卫**——事件名在列表里，依然可能在出队时被守卫或拦截器拒绝。
5. **查看本批的转移记录，排除“跳出去又跳回来”。** 自转移、或者同一次驱动里连续跳了两次又回到原状态，都会让你在调用前后看到同一个叶子名。打开 [转移记录](#查看状态与转移) 就能一眼看到中间发生了什么。

更多排错方法见 [Python 常见现象](python_tutorial.md#按现象排查)、[C++ 编译与运行](core_api.md#常见问题)、[ROS 2 节点与端点](ros2_tutorial.md#常见问题)。
