# Python API 参考 · easy_sm 0.2.0

[文档首页](https://dmoud.github.io/Easy-statemachine/) · [核心概念](https://dmoud.github.io/Easy-statemachine/concepts/) · [安装](#安装) · [第一台状态机](python_tutorial.md#第一台状态机) · [七个实战程序](python_tutorial.md) · [按现象排查](python_tutorial.md#按现象排查) · [PyPI](https://pypi.org/project/easy-statemachine/0.2.0/)

安装名是 `easy-statemachine`，导入名是 [`easy_sm`](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_python/easy_sm/__init__.py)。Python 负责声明、业务数据和回调，C++14 核心负责分层状态、历史、事件队列和任务切换。无需安装 ROS 或 colcon。每个 Python 示例都能单独运行。

| 我想做什么 | 公开类型和函数 | 常用入口 |
|---|---|---|
| 定义状态和规则 | [`Machine`](#machine) | [`on` 与条件转移](#machineon) · [子状态与历史](#分层状态和历史) |
| 处理事件或接入主循环 | [驱动和查询](#驱动和查询) | [`send`](#machinesend) · [`post`](#machinepost) · [`process_events`](#machineprocess_events) · [`tick`](#machinetick) |
| 在回调里读参数、发事件 | [`Context`](#context) | [`enter`](#machineenter) · [`update`](#machineupdate) · [`exit`](#machineexit) · [`ctx.post`](#contextpost) |
| 切换任务或重新开始 | [状态与数据](#状态与数据) | [`switch`](#machineswitch) · [`force`](#machineforce) · [`stop`](#machinestop) · [`reset`](#machinereset) |
| 在后台运行耗时动作 | [`ActionContext`](#actioncontext) · [`ActionResult`](#actionresult) | [`action`](#machineaction) · [`action_result`](#machineaction_result) · [`timeout`](#machinetimeout) |
| 在时间预算内选择下一步 | [`Task`](#task) · [`choose_task`](#choose_task) | [巡检实例](python_tutorial.md#按剩余时间选择巡检任务) |
| 查看当前状态、记录转移 | [`Status`](#status) · [`Transition`](#transition) | [`status`](#machinestatus) · [`observe`](#machineobserve) · [`graph`](#machinegraph) |
| 导出和回放记录 | [`replay_trace`](#replay_trace) | [`trace`](#machinetrace) · [`save_trace`](#machinesave_trace) |

签名中省略了 `self`。`/` 左边的参数只能按位置传入，`*` 右边的参数只能用关键字传入。`Handler` 表示传给装饰器的回调函数类型。所有时长均以秒计。

## 安装

建议先[创建虚拟环境](python_tutorial.md#安装与自检)，始终用同一个 Python 解释器运行 pip 和应用。下面两条命令可安装本页对应版本，并验证加载原生扩展、发送事件和读取状态。成功时打印 `moving`。

```sh
python -m pip install "easy-statemachine==0.2.0"
python -c "from easy_sm import Machine; print(Machine('idle').on('idle', 'go', 'moving').send('go'))"
```

| 使用场景 | 命令 |
|---|---|
| 从 PyPI 安装或升级到最新版本 | `python -m pip install --upgrade easy-statemachine` |
| 从仓库根目录编译安装 | `python -m pip install .` |
| 从本地二进制包安装，例如 Windows x64 的 CPython 3.12 | `python -m pip install dist/easy_statemachine-0.2.0-cp312-cp312-win_amd64.whl` |
| 离线选择当前解释器兼容的本地 wheel | `python -m pip install --no-index --only-binary=:all: --find-links=dist easy-statemachine` |

要求 CPython 3.10 或更新版本。发布流程为标准 CPython 3.10 至 3.15 构建 Windows x64、Linux x86-64 和 ARM64、macOS Intel 和 Apple 芯片的 wheel。安装匹配的 wheel 无需编译。如需从源码编译，请准备 C++14 编译器及对应版本的 Python 开发头文件。pip 会在构建环境中安装 pybind11 和 scikit-build-core，并在需要时安装 CMake 和 Ninja。

Windows 从源码构建可使用带有“使用 C++ 的桌面开发”组件的 Visual Studio 开发者终端。若导入时报缺少 `MSVCP140.dll` 等运行库，请安装 [Microsoft Visual C++ x64 运行库](https://aka.ms/vs/17/release/vc_redist.x64.exe)。源码安装完成后，可以在仓库根目录运行 `python easy_sm_python/examples/patrol.py`。

## 三种写法可以混用

不知道用字典、三元组还是 `on()` 声明状态图？按习惯选就行——它们底层写入同一张转移表，字典或三元组均可与 `on()` 自由混搭（复合状态需用字典声明）：

- **嵌套字典**：固定路线和父子嵌套（`$states` / `$initial` / `$history`）最直观，一眼看清结构；
- **`sm.on(源, 事件, 目标, guard=...)`**：需要给边加条件守卫，或者在代码里按条件动态补充规则时用它；
- **三元组列表 `[("idle", "go", "moving"), ...]`**：规则来自配置表、CSV 或自动生成时最顺手。

### Machine

`Machine(initial: str, transitions=None, *, max_queue_size: int = 256, trace_capacity: int = 0)`

创建一台未启动的状态机。可先用字典列出主要转移，再用 [`on()`](#machineon) 增补规则，最后用装饰器添加业务行为。

| 参数 | 取值和作用 |
|---|---|
| `initial` | 必填的顶层状态名。需要从子状态开始时，在父状态中配置 [`$initial`](#分层状态和历史) |
| `transitions` | 省略或传 `None` 表示暂不定义规则。也接受嵌套映射或由三项元组、列表组成的可迭代对象，每项依次是源状态、事件、目标状态 |
| `max_queue_size` | 正整数。限制普通事件的排队数量，也是一次同步[事件处理](#machineprocess_events)的上限 |
| `trace_capacity` | 非负整数。仅保留最近指定条数的转移判定，默认 `0` 不保留。[实时订阅](#machineobserve)可独立开启 |

**注册时机**　先声明全部规则和回调，再启动或发事件。第一次 `post()` 也会启动机器。首次启动后再注册会抛出 `RuntimeError`，`stop()` 和 `reset()` 都不会解锁声明。要改变状态图，请新建一台机器。

**命名限制**　名称须为非空字符串，不能含首尾空白或空字符。状态名片段保留 `root`、`*` 和以 `$` 开头的名称，`/` 用于分层路径。事件名不能以 `$` 或 `__sm.` 开头。名称类型有误会抛出 `TypeError`，非法名称、无效容量或错误层次配置会抛出 `ValueError`。

### 注册与运行

```python
from easy_sm import Machine

# 字典外层为源状态，内层为事件和目标状态
sm = Machine("idle", {"idle": {"go": "moving"}, "moving": {"stop": "idle"}})
sm.on("moving", "low", "charging").on("charging", "full", "idle")
sm.on("*", "sos", "estop")
sm.data["battery"] = 85  # 多个回调共享的当前电量百分比


@sm.enter("moving")
def start_motor(ctx):
    """获取这次事件携带的参数"""
    print(ctx.params["speed"], ctx.params["target"])


@sm.exit("moving")
def stop_motor():
    """退出时不需要读取上下文"""
    print("停车")


@sm.update("moving")
def check_battery(ctx):
    """返回字符串会在本次更新后提交对应事件"""
    if ctx.data["battery"] < 20:
        return "low"


sm.send("go", speed=1.5, target="A点")
assert sm.state == "moving"
sm.data["battery"] = 12  # 模拟低电量
print(sm.tick())
print(sm.send("sos"))
sm.stop()
```

程序依次打印 `1.5 A点`、`停车`、`charging` 和 `estop`。如果已有规则列表，可以将字典换成三元组序列。以下两种声明与上例的初始两条规则等价。

```python
from easy_sm import Machine

table = Machine("idle", [("idle", "go", "moving"), ("moving", "stop", "idle")])  # 批量声明
manual = Machine("idle")  # 逐条注册相同规则
manual.on("idle", "go", "moving")
manual.on("moving", "stop", "idle")
print(table.send("go"), manual.send("go"))
table.stop()
manual.stop()
```

两台机器都输出 `moving`。同一源状态和事件有多个去向时，用 [`guard=`](#条件转移) 依次注册条件。在 Python 字典中重复同一个键会覆盖前面的值。

## 分层状态和历史

```python
from easy_sm import Machine

# 在巡检的移动和检查阶段共享一条低电量规则
robot = Machine("idle", {
    "idle": {"start": "patrol"},
    "patrol": {
        "$initial": "moving",
        "$history": "deep",
        "$states": {
            "moving": {"arrived": "inspecting"},
            "inspecting": {"done": "moving"},
        },
        "low": "charging",
    },
    "charging": {"full": "patrol"},
    "*": {"emergency": "estop"},
})
print(robot.send("start"))
print(robot.send("arrived"))
assert robot.path == ["patrol", "patrol/inspecting"]
print(robot.send("low"))
print(robot.send("full"))
robot.stop()
```

打印顺序为 `patrol/moving → patrol/inspecting → charging → patrol/inspecting`。`$states` 中每个子状态都要显式声明，`$initial` 必须指定其中一个直接子状态。

### 深历史与浅历史

`$history` 决定再次进入复合状态时，从哪个子状态继续。下表假设机器人在 `patrol/inspecting/review` 时离开。巡检的初始步骤是 `moving`，检查的初始步骤是 `capture`，检查子状态本身没有开启历史。

| `patrol` 的配置 | 恢复范围 | 回充后所在位置 |
|---|---|---|
| `"none"`（默认） | 从初始子状态进入 | `patrol/moving` |
| `"shallow"`（浅历史） | 恢复直接子状态，下一层按该子状态的入口策略展开 | `patrol/inspecting/capture` |
| `"deep"`（深历史） | 恢复完整子路径 | `patrol/inspecting/review` |

参见[三种历史模式的对比实验](python_tutorial.md#回充后恢复巡检)。

### 名称解析

- 初始状态、顶层规则两端的顶层状态、装饰器指定的顶层状态会自动登记。`"*"` 仅可用作全局规则的源。
- 从子状态出发时，字典和 `on()` 中的目标短名先查同级，再逐层向外查找。找不到会抛出 `ValueError`。例如从 `patrol/moving` 跳到顶层 `charging`，需先声明该顶层状态，空规则 `"charging": {}` 即可。
- 含 `/` 的目标是完整路径。在上例首次 `robot.send()` 前添加 `robot.on("patrol/moving", "skip", "inspecting")`，目标会解析为 `patrol/inspecting`。注册装饰器和直接切换使用完整名称，例如 `@robot.enter("patrol/moving")`。

## 驱动和查询

新手选哪个驱动方法，一句话就能分清：日常单步发事件并立刻看结果用 **`send()`**；在其他线程或回调里只入队不立刻切换用 **`post()`**（回调里用 `ctx.post()`）；纯事件循环消费队列用 **`process_events()`**；只要用到了 `update`、`action` 或 `timeout`，就在主循环里定期调 **`tick()`**；需要跳过转移边直接切到某状态时用 **`switch()`** 或 **`force()`**。

| 调用 | 未运行时自动启动 | 处理队列 | 执行周期更新 | 返回 |
|---|---|---|---|---|
| [`start()`](#machinestart) | 是 | 否 | 否 | `None` |
| [`post()`](#machinepost) | 是 | 只入队 | 否 | `None` |
| [`send()`](#machinesend) | 是 | 入队后处理一批 | 否 | 最终叶子 |
| [`process_events()`](#machineprocess_events) | 是 | 处理一批 | 否 | 最终叶子 |
| [`tick()`](#machinetick) | 是 | 更新前后各一批 | 是 | 最终叶子 |
| [`switch()`](#machineswitch)、[`force()`](#machineforce) | 是 | 提交切换后处理一批 | 否 | 最终叶子 |
| [`stop()`](#machinestop)、[`reset()`](#machinereset) | 否 | 清空 | 否 | `None` |

最终叶子指本次调用结束时最内层状态的完整名称。队列中已有的事件以及回调中新投递的事件都可能改变结果。`send`、`process_events`、`switch` 和 `force` 每批最多处理 `max_queue_size` 条。`tick` 使用单独的上限。余下的事件留到后续驱动。

```python
from easy_sm import Machine

sm = Machine("idle", {"idle": {"go": "moving"}, "moving": {"arrived": "done"}})  # 两步任务


@sm.update("moving")
def arrive():
    """在下一次周期更新中模拟到达"""
    return "arrived"


sm.post("go")
print(sm.state)             # idle，首次投递已启动机器
print(sm.process_events())  # moving，处理了 go
print(sm.tick())            # done，处理了更新返回的事件
sm.stop()
```

### Machine.start

`start() -> None` 进入初始状态及其子状态，执行进入回调。运行中再次调用保留当前路径。多线程程序应在驱动线程先启动，再让其他线程投递事件。

### Machine.send

`send(event: str, /, **params) -> str | None` 投递普通事件，然后同步处理一批事件。未命中规则的事件被消费，不会因此抛错。返回状态相同也可能发生过自转移或往返转移，可用 [`trace`](#machinetrace) 确认。

`event` 按位置传入，后续所有关键字都会放入 `ctx.params`，例如 `sm.send("go", event="导航", target="A点")`。普通队列已满时抛出 `RuntimeError("QueueFull")`，此次调用不会先腾空队列。

### Machine.post

`post(event: str, /, **params) -> None` 仅投递普通事件，参数和容量限制与 `send` 相同。机器运行时可从回调或其他线程调用。停机后再次调用可能重新启动，关闭程序时应先停止外部事件来源。

### Machine.process_events

`process_events() -> str | None` 只处理一批已入队的事件。适合纯事件驱动的应用。它不会执行 `update`、检查状态超时或收取后台动作结果。

### Machine.tick

`tick() -> str | None` 先处理至多 64 条事件，再沿活跃路径从父到子更新，最后再处理至多 64 条事件。机器不会自行启动定时器。使用 `update`、`action` 或 `timeout` 时，需由应用在主循环或定时器中周期调用。

### Machine.switch

`switch(target: str, /, **params) -> str | None` 以高优先级提交协作式切换，无需从当前状态到目标的事件规则。目标必须是已声明的完整状态名，否则抛出 `ValueError`。目标名称按位置传入，例如 `sm.switch("moving", target="A点")`。

### Machine.force

`force(target: str, /, **params) -> str | None` 以最高优先级提交强制切换。目标和参数同 `switch`，队列满时可挤出较低优先级事件。两种切换都会继续处理本批其他事件，返回值可能与目标不同。参见[直接切换与排队事件](python_tutorial.md#选择继续切换还是重来)。

### Machine.stop

`stop() -> None` 退出活跃状态并清空队列，保留配置的历史、共享数据和转移记录。可重复调用。依赖退出回调做清理时，在 `finally` 中显式调用，机器被回收时不会执行用户退出函数。

### Machine.reset

`reset() -> None` 停机并清除分层状态的历史路径。下次启动从初始状态进入。已有声明、共享数据和转移记录保留。如需清空共享数据，另行调用 `sm.data.clear()`。

### 状态与数据

| 属性 | 类型 | 语义 |
|---|---|---|
| `sm.state` | `str` 或 `None` | 已发布的叶子完整名称，首次启动前和停机后为 `None` |
| `sm.path` | `list[str]` | 当前已发布路径的副本，省略隐式根节点。无活跃状态时为 `[]` |
| `sm.running` | `bool` | 机器是否在运行 |
| `sm.data` | `dict[str, Any]` | 每台机器独立的可变字典，与 `ctx.data` 是同一对象 |

要同时取得路径、驻留时间和候选事件，使用 [`sm.status()`](#machinestatus)。记录已接受或拒绝的规则可查看 [`sm.trace`](#machinetrace)。

### Machine.graph

`graph(format: str = "mermaid") -> str` 导出状态图文本。`"mermaid"` 输出 Mermaid，`"dot"` 输出 Graphviz DOT，其他格式名抛出 `ValueError`。启动前可预览，不会触发回调或冻结声明。运行中导出会标记活跃状态。参见[状态图与调试](python_tutorial.md#调试与恢复)。

## 回调上下文和并发

生命周期装饰器返回原函数，可以叠加。回调须为同步、非生成器函数，可以不接收参数，或接收一个 [`Context`](#context) 位置参数。两种签名都适用时优先传入上下文。同一状态同一阶段的多个函数按注册顺序执行。

### Machine.enter

`enter(state: str) -> Callable[[Handler], Handler]` 返回装饰器。使用 `@sm.enter("moving")` 在进入指定状态时调用回调，顺序从父到子。读取 `ctx.params` 获得触发此次进入的业务参数。普通返回值会被忽略。

### Machine.update

`update(state: str) -> Callable[[Handler], Handler]` 返回装饰器。使用 `@sm.update("moving")` 在每次 `tick()` 的更新阶段调用回调，顺序从父到子。返回 `None` 表示不发事件，返回合法事件名会将事件绑定到当前状态的本次进入编号。如果父级先离开，旧子状态的更新结果会被丢弃。

### Machine.exit

`exit(state: str) -> Callable[[Handler], Handler]` 返回装饰器。使用 `@sm.exit("moving")` 在离开指定状态时调用回调，顺序从子到父。普通返回值会被忽略。不要在由 `stop()` 或 `reset()` 触发的退出回调中再投递事件。

### Context

驱动线程传给生命周期回调和守卫的快照（属性不可重新赋值）。**新手最容易困惑的一点**：在 `enter` 回调里查 `sm.state`，看到的可能还是上一步的旧状态——因为引擎要等目标整条路径全部进入完毕才会发布新快照。因此在回调内部，请始终用 **`ctx.state`** 确认当前正在执行哪个状态，用 **`ctx.params`** 读本次事件附带的参数，用 **`ctx.data`** 读写跨状态共享数据。

| 属性 | 类型 | 内容 |
|---|---|---|
| `state`、`path` | `str`、`list[str]` | 回调所在状态的完整名称和当时的路径 |
| `event`、`params` | `str` 或 `None`、`dict[str, Any]` | 触发事件和参数字典的浅拷贝。启动和更新时分别为 `None`、`{}`。同一阶段的多个回调共享这份副本，参数值保持对象身份 |
| `data` | `dict[str, Any]` | 与 `sm.data` 共享，适合保存电量、目标等跨状态数据 |
| `dt`、`elapsed` | `float` | 更新间隔与本次状态已驻留的秒数。非更新回调的 `dt` 为零 |
| `epoch` | `int` | 本次进入的执行编号，重入同名状态会得到新编号 |

### Context.post

`ctx.post(event: str, /, **params) -> None` 在当前回调内投递普通事件，事件不绑定本次进入编号。已离开回调或机器不再运行时，使用旧上下文投递会抛出 `RuntimeError`。参见[一次发送走过多个状态](python_tutorial.md#回调中的后续事件)。

### 线程和异常

- 进入、退出、周期更新、守卫和观测回调都在驱动线程执行。并发或递归调用 `send`、`tick`、`stop` 等驱动方法会抛出 `RuntimeError`。在生命周期回调中改用 `ctx.post`，在其他线程中使用已启动机器的 `sm.post`。共享数据的跨线程复合读写由应用自行同步。参见[多线程示例](python_tutorial.md#接入自己的程序)。
- 生命周期回调或守卫抛错时，绑定层请求停机，跳过后续用户生命周期回调，把原始异常交还驱动者。已完成的业务操作不会回滚。关键资源还需在调用方的 `finally` 中清理。
- 后台动作产生的普通异常进入[重试和结算](#machineaction)，观测回调的普通异常只会[记录到日志](#machineobserve)。

## 条件转移

### Machine.on

`on(source: str, event: str, target: str, *, guard=None) -> Machine`

登记一条规则并返回当前机器，可连续调用。`source` 可以是状态完整名称或全局通配符 `"*"`。`event` 是触发事件，`target` 按[分层名称规则](#分层状态和历史)解析。省略 `guard` 表示无条件接受。

```python
from easy_sm import Machine

sm = Machine("checking")  # 根据本次读数决定去向
sm.on("checking", "sample", "ready", guard=lambda ctx: ctx.params["feet"] == 4)
sm.on("checking", "sample", "adjust")
print(sm.send("sample", feet=3))  # 输出 adjust
sm.stop()
```

**匹配顺序**

1. 事件出队时先检查全局规则，再从叶子向父级逐层查找。同组按注册顺序判断，首个返回 `True` 的规则生效。条件全部失败时可以继续向上查找。
2. 同源同事件最多有一条无条件规则，且必须位于该组最后。字典和三元组中的普通规则也属于无条件规则。在其后追加同组规则会抛出 `ValueError`。
3. 守卫是零参数或接收一个 `Context` 的同步函数，必须返回 `bool`，其他返回类型会抛出 `TypeError`。守卫抛错会导致停机并将错误交给驱动者，本次不再执行后续规则。

全局守卫看到当前叶子的 `ctx.state`，其他守卫看到规则所在的状态。各条守卫有独立的参数字典浅拷贝。建议守卫只读数据，将业务动作放到进入或更新回调。

## 后台动作与超时

使用 [`action`](#machineaction) 让耗时函数在后台执行，用 [`timeout`](#machinetimeout) 限制整段状态的驻留时间。**两者都需要主循环周期调用 `tick()`**——单独调用 `send()` 或 `process_events()` 不会收取后台结果、推进重试或检查时限。

> **普通函数 vs `async def` 怎么写才容易取消？** 同步动作需要等待时，推荐用 `ctx.cancel_event.wait(秒数)` 代替 `time.sleep(秒数)`，退出状态或超时能立刻唤醒；`async def` 协程使用 `await asyncio.sleep(...)` 等可等待对象，取消时会收到 `asyncio.CancelledError`。两者都会在后台独立工作线程里运行，不会卡住主循环。

```python
import time

from easy_sm import ActionContext, Machine

sm = Machine("scan", {"scan": {"done": "ready", "failed": "stop", "expired": "stop"}})  # 扫描任务
sm.timeout("scan", 8, "expired")


@sm.action("scan", timeout=2, retries=1, retry_delay=0.01)
def scan(ctx: ActionContext) -> float:
    """模拟首次丢帧，重试时返回置信度"""
    if ctx.attempt == 1:
        raise TimeoutError("未收到图像")
    return 0.96


try:
    while sm.tick() == "scan":
        time.sleep(0.005)
    result = sm.action_result("scan")  # 已结算的最后一次尝试
    if result is not None and result.ok:
        print(sm.state, result.attempt, result.value)  # 输出 ready 2 0.96
    else:
        print(sm.state, result.error if result else "状态超时")
finally:
    sm.stop()
```

[完整巡检示例](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_python/examples/mission.py) 演示如何把普通函数换成 `async def`，结合任务选择、条件分支和回放。

### Machine.action

`action(state, *, success="done", failure="failed", timeout=None, retries=0, retry_delay=0.0) -> Callable[[Handler], Handler]`

用 `@sm.action("scan")` 为一个状态登记一个后台动作。装饰器返回原函数。动作可以是普通函数或 `async def`，接收零个参数或一个 [`ActionContext`](#actioncontext)。进入该状态的用户回调全部成功后才提交。后台协程在工作线程自己的事件循环中执行。

| 参数 | 约束和作用 |
|---|---|
| `state` | 状态完整名称，每个状态最多一个动作。重复注册抛出 `ValueError` |
| `success`、`failure` | 正常返回、重试用尽后分别投递的事件名。还需要用转移表或 `on` 声明对应去向 |
| `timeout` | `None` 表示单次尝试不限时，否则为正有限秒数，包含等待工作槽的时间。工作线程记录实际完成时刻，按时完成的任务不会因下次驱动较晚而超时 |
| `retries` | 非负整数，表示首次执行以外的额外尝试次数。`1` 表示最多尝试两次 |
| `retry_delay` | 非负有限秒数，从驱动线程判定本次失败起算。等待间隔不占用下次尝试的执行时限 |

**成功与失败**　正常返回值包括 `None` 和 `False`，都会触发成功事件。需要重试的失败请抛出异常。普通异常或超时会按配置重试，`KeyboardInterrupt` 等控制流异常会交还驱动线程。请先取到实际结果，避免返回 Future、嵌套协程或生成器。数值参数类型错误抛出 `TypeError`，超出范围抛出 `ValueError`。

### ActionContext

工作线程收到的单次尝试快照。

| 属性 | 类型 | 语义 |
|---|---|---|
| `state`、`event` | `str`、`str` 或 `None` | 完整状态名、触发本次进入的事件 |
| `params` | `Mapping[str, Any]` | 用户进入回调执行前保存的参数字典只读浅拷贝，值仍和调用方共享 |
| `epoch`、`attempt` | `int` | 进入编号和从 1 开始的尝试次数。重试时沿用进入编号 |
| `cancelled`、`cancel_event` | `bool`、`threading.Event` | 是否收到取消请求，以及支持 `wait()` 的取消信号 |

**退出和取消**　退出时先发出取消请求，再执行用户退出回调。同步动作要主动检查 `ctx.cancelled`，并给阻塞调用设置自身的超时。协程会收到取消请求。停机不会等待阻塞线程，解释器退出时仍可能等待。

每台机器最多同时占用四个工作槽。同名状态的旧尝试结束前不会再次提交该状态的工作，迟到的旧结果也不会推动新一轮同名状态。不同状态的动作可以并行，独占硬件的互斥由应用负责。

### Machine.action_result

`action_result(state: str) -> ActionResult | None` 返回该状态最近一次已结算的最终结果。没有注册动作、尚未结算或正在重试时返回 `None`。动作在该状态的用户更新回调之后结算。可在结果事件的守卫或 `tick()` 返回后检查结果。

离开该状态后仍能读取已结算的结果。重入时会在用户进入回调之前清除旧结果。

### ActionResult

| 属性 | 类型 | 语义 |
|---|---|---|
| `state`、`epoch`、`attempt` | `str`、`int`、`int` | 完整状态名、进入编号和最终尝试序号 |
| `value`、`error` | `Any`、`BaseException` 或 `None` | 正常返回的业务值或失败时保留的异常 |
| `ok`、`timed_out` | `bool` | 分别表示无异常、异常属于 `TimeoutError`。动作主动抛出 `TimeoutError` 也会标记超时 |

### Machine.timeout

`timeout(state: str, seconds: float, event: str = "timeout") -> Machine`

为整个状态设置驻留时限，返回当前机器。`seconds` 必须是正有限数，覆盖所有动作尝试、等待和重试间隔。达到阈值后由周期更新产生一次事件，即使守卫拒绝也不会重复触发。重入后重新计时。同一状态可设置不同事件，重复注册同名计时器会抛出 `ValueError`。

超时事件和动作结果都绑定本次进入编号，沿用全局、叶子、父级的匹配顺序。计时器只产生事件，要取消仍在运行的动作，需配置对应的离开转移。父子状态同时有动作时建议使用不同的事件名，例如 `stage_done` 和 `step_done`，以免子状态先处理父级的结果。

## 任务选择

当你手头有一组候选任务（各自有耗时、路程和收益），想在“剩余时间扣掉返程预留时间”的预算里挑出下一步最划算的一个事件时，用 `Task` + `choose_task`。它像机器人倒计时做题：先淘汰来不及做完的，再默认挑每秒收益 `reward / cost` 最高的那一道，**只返回选中的事件名（或 `None`），不会自己修改状态机**。

```python
from easy_sm import Task, choose_task

tasks = [  # 路程用米，耗时用秒
    Task("near", duration=2, distance=3, reward=5),
    Task("far", duration=4, distance=12, reward=20),
]
print(choose_task(tasks, remaining=12, speed=1, reserve=3))  # 输出 near
print(choose_task(tasks, remaining=6, speed=1, reserve=3))  # 输出 None
```

### Task

`Task(event: str, duration: float, *, distance: float = 0.0, reward: float = 1.0, enabled: bool = True)`

不可变候选任务，可通过同名属性读回各参数。`event` 是选中时要返回的事件名，`duration` 是任务本身所需秒数，`distance` 是路程，`reward` 是预计收益，`enabled` 控制是否参与本轮选择。用时、距离和收益必须是非负有限数。用时与距离不能同时为零。

### choose_task

`choose_task(tasks, *, remaining, speed=1.0, reserve=0.0, score=None) -> str | None`

单次遍历可迭代的 `Task` 集合，选择下一项任务。返回选中的事件名或 `None`，不会自行投递事件或规划整条路线。可从 [`update`](#machineupdate) 函数中直接返回。

1. 跳过未启用的任务。预计耗时 `cost = duration + distance / speed`。`speed` 必须为正有限数，距离和速度使用相同长度单位。
2. 只保留 `cost <= remaining - reserve` 的任务。剩余秒数 `remaining` 和预留秒数 `reserve` 都必须为非负有限数。无可用预算时直接返回 `None`。
3. 默认选 `reward / cost` 最高的任务。也可提供同步评分函数 `score(task, cost)`，对每个可行任务调用一次，须返回有限实数。同分时选耗时短的，仍相同时选最先出现的。

数值参数不接受布尔值。错误的参数类型会引发 `TypeError`，数值越界或非有限会引发 `ValueError`。上例第一轮可用 9 秒，只有耗时 5 秒的近处任务符合要求。第二轮只剩 3 秒可用。参见[带返程预留时间的巡检实例](python_tutorial.md#按剩余时间选择巡检任务)。

## 实时观测与离线回放

```python
from pathlib import Path
from tempfile import TemporaryDirectory

from easy_sm import Machine, Transition, replay_trace

sm = Machine("idle", {"idle": {"go": "moving"}}, trace_capacity=8)  # 保留最近八条判定


@sm.observe
def report(record: Transition) -> None:
    """逐条显示转移判定"""
    print(record.source, record.event, record.state)


sm.send("go")  # 回调打印 idle go moving
print(sm.status().path)  # 输出 ('moving',)
sm.stop()

with TemporaryDirectory() as folder:
    path = Path(folder) / "run.jsonl"  # 用临时目录演示保存和读取
    sm.save_trace(path)
    print([record.state for record in replay_trace(path)])  # 输出 ['moving']
```

### Machine.status

`status() -> Status` 一次查询返回一份不可变快照。读取不会启动机器、冻结声明或执行守卫。在生命周期回调中，若要判断当前正在执行哪个状态，应查看 `ctx.state`。

### Status

| 属性 | 类型 | 语义 |
|---|---|---|
| `running`、`state` | `bool`、`str` 或 `None` | 最近发布的运行标志和叶子完整名称 |
| `path` | `tuple[str, ...]` | 最近发布的完整状态路径。`sm.path` 返回的是列表 |
| `elapsed` | `float` | 叶子状态已驻留的秒数 |
| `events` | `tuple[str, ...]` | 当前路径的候选事件名，包括有守卫的规则。实际是否接受需等事件出队时判断 |

### Machine.observe

`observe(handler: Handler) -> Handler` 在首次驱动前注册接收一个 `Transition` 的同步函数，并返回原函数。用作装饰器时写 `@sm.observe`。函数签名不符会抛出 `TypeError`。

每批处理完后，驱动线程按顺序通知每一次判定。即使 `trace_capacity=0` 也能收到通知。回调抛出的普通异常会写入日志，后续订阅者仍可接收通知。耗时写入建议转给其他线程。

### Transition

一条不可变的转移判定记录。

| 属性 | 类型 | 语义 |
|---|---|---|
| `timestamp`、`elapsed` | `float` | 自本机首次启动以来的秒数，以及判定时在源叶子中已驻留的秒数 |
| `source`、`target` | `str` | 转移前的叶子、决定进入的叶子。守卫全部拒绝时目标为空字符串 |
| `event`、`accepted` | `str`、`bool` | 触发判定的事件和核心是否接受了转移 |
| `reason` | `str` | 补充原因。直接切换为 `switch` 或 `force`，守卫拒绝为 `Guard rejected`，普通转移可为空 |
| `state` | `str` | 接受时返回目标叶子，拒绝时返回源叶子。此属性由其他字段计算，不单独写入日志 |

同组守卫全部拒绝且没有其他匹配时记录一次拒绝。没有匹配规则的事件、启动、停止和动作内部重试不会额外产生记录。接受表示核心已经选中规则，如果目标进入回调随后抛错，机器仍会停机。

### Machine.trace

`sm.trace` 是只读属性，返回 `tuple[Transition, ...]` 快照。构造机器时设置 `trace_capacity` 可保留最近若干条判定。默认容量为零，返回 `()`，无订阅时也不会挂载原生观测器。停机或重置后仍可读取已有记录。

### Machine.save_trace

`save_trace(path: str | Path) -> None` 将当前快照覆盖写入 UTF-8 JSON Lines 文件，每行一条判定。只保存缓冲区内的记录，不会序列化用户参数、共享字典和动作结果。若未开启记录，写出的文件为空。请先创建目标目录。

### replay_trace

`replay_trace(path: str | Path, *, speed: float | None = None) -> Iterator[Transition]`

按文件顺序逐条读取判定，无需创建机器，不会执行原机器的回调。默认立即读取。`speed` 为正有限数时，以首条记录为起点按相对间隔回放，例如 `speed=1` 为原速，`speed=2` 为两倍速。

迭代时才打开文件并校验内容。倍速无效会抛出 `ValueError`，记录字段无效或时间戳回退时抛出带行号的 `ValueError`。读写文件失败时，文件系统异常会交给调用方。

## 本地性能对比

安装待测版本后，从源码根目录运行 `python easy_sm_python/benchmarks/benchmark.py`。在 0.2.0 加上 `--features` 可以同时测量条件判断和保留最近 128 条记录的自转移。输出为各场景的单次中位耗时，单位是纳秒。`post_process_32` 表示投递并处理 32 条事件的整批时间。对比版本时请使用相同的解释器、构建配置和机器，并关闭其他高负载任务。

## 维护和发布

在仓库根目录构建并运行测试。默认的 `python -m build` 先生成源码包，再使用它构建当前解释器的 wheel。

```sh
python -m pip install build pytest
python -m build
python -m pip install --no-index --find-links=dist --only-binary=:all: easy-statemachine
python -m pytest -q easy_sm_python/tests
```

GitHub Actions 的 `Python wheels and PyPI` 工作流默认只构建并验证，生成源码包及各平台 wheel。可在仓库的 Actions 页面手动运行。正式发布时在 `main` 运行并启用 `publish`。发布任务使用独立的 `pypi` 环境和短期身份凭据，工作流文件名为 `python-release.yml`。首次发布由项目所有者在 [PyPI 可信发布设置](https://pypi.org/manage/account/publishing/) 完成授权。后续发布先更新 `pyproject.toml` 的版本号。

Apple 芯片构建默认使用 `macos-26` 原生运行器，也可选择 `macos-15`。两种原生主机都无法分配时，可把 `macos_arm_runner` 设为 `macos-15-intel`，通过 [cibuildwheel 的 macOS 交叉编译](https://cibuildwheel.pypa.io/en/latest/platforms/) 生成 ARM64 版本。该模式会校验二进制架构和 Python 初始化入口，Intel 主机无法执行 ARM64 版本的运行时测试。
