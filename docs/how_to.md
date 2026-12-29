# 常见任务与排错

[文档首页](index.md) · [按接口名查找](api.md) · [Python 示例](python_tutorial.md) · [C++ 示例](cpp_tutorial.md) · [ROS 2 示例](ros2_tutorial.md)

## 选择驱动方式

先看状态里有没有必须定期执行的工作。只有外部事件会推动状态机时，可以按需处理队列。需要超时、重试、周期更新或异步清理时，给应用安排定时调用。

| 需求 | Python | C++ | 需要留意 |
|---|---|---|---|
| 在主线程直接处理一个输入 | `sm.send("start")` | `postEvent("start")` 后调用 `processEvents()` | 这批还可能处理队列中尚未消费的其他事件 |
| 在其他线程提交结果 | `sm.post("ready")` | `postEvent("ready")` | 先在驱动线程启动机器，由该线程负责消费 |
| 已有控制循环或定时器 | `sm.tick()` | `sm->tick()` | 调用频率决定多久能检查到期条件或动作结果 |
| 使用 ROS 2 桥接器 | 通过 ROS 客户端调用服务 | [BridgeOptions](ros2_interface.md#bridgeoptions) | 默认自动驱动为 20 Hz，设为零后由应用驱动核心 |

以下程序展示一次入队与一次消费之间的区别。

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

如果要在进入回调中触发下一个事件，用 [`ctx.post()`](python_api.md#contextpost)。不要从同一台机器的同步回调里递归调用 `send` 或 `tick`。

## 按条件选择分支

先注册条件，再注册同组的无条件备用规则。下面两台机器使用同一个事件 `sample`，分别拿到不同的置信度。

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

同一层只选首个通过的规则。如果希望条件不通过时交给父状态，就省去这一层的无条件备用规则。全局规则 `"*"` 会先于叶子状态匹配。参见 [Python 守卫](python_api.md#machineon)和 [C++ 的可编译示例](core_api.md#守卫与动作)。

## 设置两种超时

假设相机单次识别最多 2 秒，失败可重试两次，整个扫描阶段预算为 5 秒。单次尝试的时限和整个阶段的时限可以同时配置。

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

- [`action(timeout=2, retries=2)`](python_api.md#machineaction) 给每次尝试单独计时，总共最多尝试三次。正常返回即成功，业务函数仅返回 `False` 不会触发重试。
- [`sm.timeout("scan", 5, "expired")`](python_api.md#machinetimeout) 从本次进入状态开始计时，包括等待和重试的时间。只有 `tick()` 才会检查时限。示例中若走 `expired` 分支，可能还没有已结算的动作结果。
- 同步动作需要配合取消。为阻塞的 SDK 调用设置自己的超时，并在耗时循环中检查 [`ctx.cancelled`](python_api.md#actioncontext)。状态机无法强制结束已经阻塞的线程。

C++ 的 [`StateConfig::timeout`](core_api.md#时间配置) 控制状态驻留时间，超时事件由 `onTimeout` 规则处理。ROS 2 [ExecuteTask.timeout_sec](ros2_interface.md#executetask) 控制动作目标等待的时限，超时后需要单独确认实际叶子状态。

## 隔离旧任务的结果

假设机器人离开 `scan` 后很快重新进入，新旧两次任务的状态名相同。只比较状态名会让旧任务的结果误入新任务。

| 入口 | 做法 |
|---|---|
| Python 后台动作 | 使用 [`@sm.action`](python_api.md#machineaction)。返回结果，由驱动线程按本次进入编号结算。不要让工作线程再手工发送同一个完成事件 |
| C++ 异步回调 | 启动任务时保存 `ctx.epoch()` 并按值复制 `StateContext`，异步返回时调用 [`postEventIfCurrent`](core_api.md#statecontext)。退出后使用普通 `postEvent` 会失去世代校验 |
| ROS 2 动作或服务客户端 | 利用 [RosActionState](ros2_interface.md#rosactionstate) 或 [RosServiceState](ros2_interface.md#rosservicestate) 的生命周期管理，覆写结果处理时沿用执行世代校验 |

需要有序切换到指定任务时，C++ 可以用 [`switchTaskAsync`](core_api.md#任务切换与回执)。提交后应继续驱动，并在将来值就绪后检查结果。直接请求切换与投递一个匹配转移规则的事件有不同的校验流程。

## 查看状态与转移

Python 可以同时查看**当前快照**和**最近几次转移的结果**。下面只保留最后两次判定，先投递一个未定义的事件，再触发一次守卫拒绝和一次通过。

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

完全没有匹配规则的 `unknown` 不产生转移记录。若想保留判定并在事后逐条查看，可用 [`save_trace`](python_api.md#machinesave_trace) 与 [`replay_trace`](python_api.md#replay_trace)。回放只读取记录，不会调用动作函数。

| 要看的内容 | Python | C++ | ROS 2 |
|---|---|---|---|
| 当前活跃路径 | `sm.path` | `sm->activeStatePath()` | `~/status` 中的 `state.active_path` |
| 候选事件 | `sm.status().events` | `sm->availableEvents()` | `~/status` 中的 `available_events` |
| 实际转移 | [@sm.observe](python_api.md#machineobserve) | [IStateMachineObserver](core_api.md#hooks) | [~/transitions](ros2_interface.md#transitionevent) |
| 状态图 | `sm.graph("dot")` | `sm->exportGraph(DotExporter{})` | [ListStates](ros2_interface.md#liststates) 的 `graph_format` 选 `dot` 或 `mermaid` |

## 事件没有改变状态

1. **确认读到正确的机器。** 通用 ROS 节点默认使用 `/easy_sm_node/`，巡检示例使用 `/patrol_demo_node/`。先在同一命名空间查询 [GetStatus](ros2_interface.md#getstatus)。
2. **确认事件进入队列。** C++ 检查 `postEvent` 的返回码，ROS 2 检查 `accepted` 和 `error_code`。遇到 `QueueFull` 时先找出积压原因，例如在回调里阻塞或从未消费队列。
3. **确认执行过驱动。** `post` 和 `postEvent` 入队后需要应用消费。等待更新或后台动作时必须调用 `tick()`。ROS 2 的 `tick_rate_hz` 为零时，桥接器不会自动推进状态机。
4. **确认有匹配规则。** 检查大小写、当前路径和全局规则。候选事件列表不执行守卫，即使事件名在列表中，也可能被条件拒绝。
5. **检查本批记录。** 自转移、一次驱动内连续转移又回到原点，都会让前后叶子名称相同。查看 [转移记录](#查看状态与转移) 分辨发生了什么。

更多排错方法见 [Python 常见现象](python_tutorial.md#按现象排查)、[C++ 编译与运行](core_api.md#常见问题)、[ROS 2 节点与端点](ros2_tutorial.md#常见问题)。
