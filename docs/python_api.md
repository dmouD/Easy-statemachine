# Easy-statemachine 的 Python 接口

第一次使用请先看 [Python 分层状态机实战教程](python_tutorial.md)。教程提供七个可以单独运行的程序和预期输出，包含 [浅历史与深历史的对比实验](python_tutorial.md#回充后恢复巡检)。

发行包叫 `easy-statemachine`，导入时写 `from easy_sm import Machine`。Python 负责整理声明、业务数据和回调，C++14 核心负责分层状态、历史、事件队列和任务切换。无需 ROS 或 colcon。默认由应用线程驱动，显式注册后台动作后才会按需创建工作线程。

## 安装

从 0.1.0 升级可运行 `python -m pip install --upgrade easy-statemachine`。下面列出几种安装方式。建议先创建虚拟环境，并始终用同一个 Python 解释器运行 pip 和应用。

| 使用场景 | 命令 |
|---|---|
| 从 PyPI 安装已发布版本 | `python -m pip install easy-statemachine` |
| 从仓库根目录编译安装 | `python -m pip install .` |
| 从本地二进制包安装，例如 Windows x64 的 CPython 3.12 | `python -m pip install dist/easy_statemachine-0.2.0-cp312-cp312-win_amd64.whl` |
| 离线选择当前解释器兼容的本地 wheel | `python -m pip install --no-index --only-binary=:all: --find-links=dist easy-statemachine` |

要求 CPython 3.10 或更新版本。发布流程为标准 CPython 3.10 至 3.15 构建 Windows x64、Linux x86-64 和 ARM64、macOS Intel 和 Apple 芯片的 wheel。安装匹配的 wheel 无需编译。如需从源码编译，请准备 C++14 编译器及对应版本的 Python 开发头文件。pip 会在构建环境中安装 pybind11 和 scikit-build-core，并在需要时安装 CMake 和 Ninja。

Windows 从源码构建可使用带有“使用 C++ 的桌面开发”组件的 Visual Studio 开发者终端。若导入时报缺少 `MSVCP140.dll` 等运行库，请安装 [Microsoft Visual C++ x64 运行库](https://aka.ms/vs/17/release/vc_redist.x64.exe)。源码安装完成后，可以在仓库根目录运行 `python easy_sm_python/examples/patrol.py`。

## 三种写法可以混用

同一台机器可以先用字典列出主要转移，再用 `on()` 增补全局规则，最后用装饰器添加业务行为。

```python
from easy_sm import Machine

# 字典外层为源状态，内层为事件和目标状态
sm = Machine("idle", {"idle": {"go": "moving"}, "moving": {"stop": "idle"}})
sm.on("moving", "low", "charging").on("charging", "full", "idle")
sm.on("*", "sos", "estop")
sm.data["battery"] = 85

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
sm.data["battery"] = 12
assert sm.tick() == "charging"
assert sm.send("sos") == "estop"
```

如果已有规则列表，可以把字典换成三元组序列。以下两种声明与上例的初始两条规则等价。

```python
from easy_sm import Machine

table = Machine("idle", [("idle", "go", "moving"), ("moving", "stop", "idle")])
manual = Machine("idle")
manual.on("idle", "go", "moving")
manual.on("moving", "stop", "idle")
assert table.send("go") == manual.send("go") == "moving"
```

- `Machine(initial, transitions=None, *, max_queue_size=256, trace_capacity=0)` 只准备声明。首次启动前可继续添加规则或回调。首次启动后声明固定，停止和重置都不会解锁声明。
- 顶层初始状态、转移两端和装饰器指定的顶层状态会自动登记。只有源状态能写 `"*"`，全局转移优先，其余事件从活跃叶子依次向父级匹配。未匹配的事件会被消费。
- 同源同事件允许多条[条件转移](#条件转移)，无条件分支只能注册一次并放在最后。状态名保留 `root`、`*`、以 `$` 开头的名称及路径分隔符 `/`。事件名不能以 `$` 或 `__sm.` 开头。
- 回调可以不接收参数，或接收一个 `Context` 位置参数。两种签名都适用时优先传入上下文。装饰器可叠加，同一阶段的多个函数按注册顺序执行。请使用同步函数。

## 分层状态和历史

```python
from easy_sm import Machine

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
assert robot.send("start") == "patrol/moving"
assert robot.send("arrived") == "patrol/inspecting"
assert robot.path == ["patrol", "patrol/inspecting"]
assert robot.send("low") == "charging"
assert robot.send("full") == "patrol/inspecting"
```

`$states` 中的每个子状态都要显式声明，`$initial` 必须指定其中一个直接子状态。`$history` 的默认值为 `"none"`，每次进入从初始子状态开始。`"shallow"` 恢复直接子状态，`"deep"` 恢复上次离开时的完整路径。

嵌套状态作为转移源时，字典和 `on()` 的目标短名都会先查找同级状态，再向外层查找。带斜杠的目标是完整路径。例如，在上例第一次 `robot.send()` **之前**添加 `robot.on("patrol/moving", "skip", "inspecting")`，目标会解析为 `patrol/inspecting`。注册装饰器和直接切换时使用完整名称，例如 `@robot.enter("patrol/moving")`。进入顺序从父到子，退出顺序从子到父。

## 驱动和查询

| 接口 | 行为 |
|---|---|
| `start()` | 显式启动，重复启动会保留当前状态 |
| `send(event, **params)` | 按需启动、入队并处理一批事件，返回最终叶子名称 |
| `post(event, **params)` | 按需启动后仅入队，交给下一次驱动处理 |
| `process_events()` | 按需启动，只处理一批事件，不调用周期更新 |
| `tick()` | 按需启动，处理事件，从父到子执行更新，再处理更新结果 |
| `switch(target, **params)` | 协作式直接切换到已声明状态，再处理该批次事件 |
| `force(target, **params)` | 以最高优先级强制直接切换，队列满时可挤出较低优先级事件 |
| `stop()` | 退出状态并清空队列，保留配置的历史和共享数据 |
| `reset()` | 停止并清除历史，保留共享数据。需要清空时再调用 `sm.data.clear()` |
| `state`、`path`、`running` | 已发布的叶子完整名称、活跃完整名称列表、运行标志。首次启动前和停止后分别为 `None`、`[]`、`False` |
| `graph()`、`graph("dot")` | 返回 Mermaid 或 Graphviz DOT 文本。预览不会触发回调或冻结声明 |

事件和目标名称按位置传入，余下的关键字全部作为参数，允许 `sm.send("go", event="导航")` 或 `sm.switch("moving", target="A点")`。同步驱动中的 `send`、`process_events`、`switch` 和 `force` 每次最多处理 `max_queue_size` 个事件，防止回调持续产生新事件导致调用无法返回。`tick` 沿用核心的上限，更新前后各最多处理 64 个事件。剩余事件留在队列中。普通事件在队列满时抛出 `RuntimeError("QueueFull")`。

## 回调上下文和并发

| 属性或方法 | 用途 |
|---|---|
| `ctx.state`、`ctx.path` | 正在执行回调的状态和当时的路径。进入回调中机器的已发布快照可能仍指向上一个状态 |
| `ctx.event`、`ctx.params` | 当前触发事件和参数字典的浅拷贝。启动和更新时为 `None`、`{}`。参数值保持 Python 对象身份 |
| `ctx.data` | 与 `sm.data` 相同的共享字典，适合保存电量、任务目标等跨状态数据 |
| `ctx.dt`、`ctx.elapsed` | 更新间隔秒数和本次状态已驻留的秒数 |
| `ctx.epoch` | 本次进入状态的执行世代号，再次进入会得到新编号 |
| `ctx.post(event, **params)` | 仅在当前回调执行且机器仍运行时投递普通事件，旧上下文不能重启机器 |

更新回调返回 `None` 表示无事件，返回字符串会提交绑定本次执行世代的事件。如果父级先离开，旧子状态的结果会被核心丢弃。进入和退出回调的普通返回值会被忽略。

进入、退出、周期更新、守卫和观测回调均在驱动线程同步执行。并发或递归调用 `send`、`tick` 等驱动方法会抛出 `RuntimeError`。其他线程需要提交事件时，先在驱动线程启动机器，再使用 `sm.post()`。不要在停止或重置触发的退出回调中提交事件。对共享数据的跨线程复合读写由应用自行同步。

回调抛错时，绑定层请求核心停止，跳过本次后续用户回调，并把原始异常交还调用方。已完成的业务操作不会自动回滚。依赖退出回调来清理资源的应用应显式调用 `stop()`，对象被回收时不会调用用户退出函数。

## 条件转移

用 `sm.on(source, event, target, guard=predicate)` 声明条件。和其他规则一样，必须在首次驱动之前完成注册。守卫在事件出队时同步执行，可以用零参数函数或接收一个 `Context`，返回值必须是 `bool`。

```python
from easy_sm import Machine

sm = Machine("checking")  # 同一个事件可以根据本次读数决定去向
sm.on("checking", "sample", "ready", guard=lambda ctx: ctx.params["feet"] == 4)
sm.on("checking", "sample", "adjust")
sm.send("sample", feet=3)
assert sm.state == "adjust"
sm.stop()
```

- 先匹配全局规则，再从叶子向父级逐层查找。同一层按注册顺序判断，首个返回 `True` 的规则生效。条件全部失败时可以继续向上查找。无条件规则放在同组最后，字典或三元组中的普通规则也属于无条件规则。
- 全局守卫看到当前叶子的 `ctx.state`，其他守卫看到规则所在的状态。各条守卫有独立的参数字典浅拷贝。建议守卫只读数据，将动作放到进入或更新回调。
- 守卫抛错或返回非法值会导致停机并将错误交给驱动者，本次不再执行后续规则。

## 后台动作与超时

运行 [后台巡检示例](../easy_sm_python/examples/mission.py) 可以同时观察动作重试、条件分支和记录回放。普通生命周期回调及守卫保持同步，只有显式使用 `@sm.action` 才会启用工作线程。

| 调用 | 语义 |
|---|---|
| `@sm.action(state, success="done", failure="failed", timeout=None, retries=0, retry_delay=0.0)` | 每个状态最多注册一个后台动作。可以使用普通函数或 `async def`，接收零个参数或一个 `ActionContext`。进入该状态的用户回调全部成功后提交 |
| `sm.action_result(state)` | 返回最近一次已结算的 `ActionResult`，未结算时返回 `None`。重新进入该状态时先清除旧结果，进入下一状态后仍能查询前一状态的结果 |
| `sm.timeout(state, seconds, event="timeout")` | 针对整个状态的驻留时限，达到阈值后由更新回调产生一次事件。重入后重新计时。同一状态可设不同事件，不可重复设置同名计时器 |

**时间和重试**　所有时间参数以秒为单位。动作的 `timeout` 限制单次尝试，未设置时没有动作时限。等待工作槽也计入该时限。动作抛出普通异常或超时后，最多额外尝试 `retries` 次，间隔为 `retry_delay`。工作线程记录实际完成时刻，已按时完成的任务不会因下一次驱动较晚而超时。状态计时器覆盖所有尝试及间隔。

**结果和调度**　驱动线程必须周期调用 `tick()` 来结算动作、推进重试和检查时限。单独调用 `send()` 或 `process_events()` 不会执行周期更新。动作正常返回的任何业务值（包含 `None` 和 `False`）都会产生成功事件。需要重试的失败请抛出异常。返回前请先取得实际结果，避免将 Future 或嵌套协程当作结果。后台协程在工作线程自己的事件循环中执行。

| 对象 | 可读字段 |
|---|---|
| `ActionContext` | `state`、`event`、`epoch`、从 1 开始的 `attempt`、进入参数的只读浅拷贝 `params`、布尔属性 `cancelled` 和线程取消信号 `cancel_event` |
| `ActionResult` | `state`、`epoch`、`attempt`、正常返回的 `value` 或失败的 `error`，以及 `ok`、`timed_out`。动作主动抛出 `TimeoutError` 也会标记超时 |

**退出和取消**　退出时先发出取消请求，再执行用户退出回调。同步动作应检查取消信号，并给阻塞调用设置自身的超时。协程会收到取消请求。每台机器最多同时占用四个工作槽。同名状态的旧尝试结束之前不会重复提交该状态的工作，不同状态的动作可以并行。需要独占硬件时由应用管理互斥。迟到的旧结果不能推动新一轮同名状态。请用 `try ... finally` 显式调用 `stop()`。停机不会等待阻塞线程，解释器退出时仍可能等待。

动作结果和状态超时通过更新回调返回普通事件，沿用全局、叶子、父级的匹配顺序。父子状态同时有动作时，建议使用不同的结果事件名，例如 `stage_done` 和 `step_done`，以免子状态先处理父级结果。

## 任务选择

`Task(event, duration, *, distance=0.0, reward=1.0, enabled=True)` 描述一个候选任务。`duration` 是任务本身所需秒数，`distance` 是前往目标的路程，两者不能同时为零。收益、距离和用时须为非负有限数。

`choose_task(tasks, *, remaining, speed=1.0, reserve=0.0, score=None)` 单次遍历候选，返回选中的事件名或 `None`，不会自行投递事件。可从更新函数中直接返回。它适合挑选下一项任务，不会规划整条路线。

1. 跳过未启用的任务。预计耗时 `cost = duration + distance / speed`，速度必须为正，距离与速度使用相同长度单位。
2. 只保留 `cost <= remaining - reserve` 的任务。`remaining` 和 `reserve` 分别是剩余秒数和预留秒数。
3. 默认按 `reward / cost` 从高到低选择，也可以传入 `score(task, cost)` 返回有限实数。并列时选耗时短的，仍相同时选最先出现的。

## 实时观测与离线回放

`sm.status()` 在一次查询中返回不可变的 `Status`。其中 `running`、`state` 和 `path` 反映最近发布的活跃路径，`elapsed` 是叶子状态驻留秒数，`events` 是候选事件名。查询不会执行守卫。生命周期回调中请用 `ctx.state` 查看正在执行的状态。

| 操作 | 行为 |
|---|---|
| `Machine("idle", trace_capacity=256)` | 启用有界记录，保留最近 256 条转移判定。默认容量为 0，未订阅时不挂载原生观测器 |
| `@sm.observe` | 首次驱动前登记接收一个 `Transition` 的同步函数。在驱动线程处理完本批后，按原顺序通知每一步。即使容量为零仍能收到通知。耗时写入请转交其他线程 |
| `sm.trace` | 获取不可变记录元组。停机或重置后仍可读取。保存范围限于缓冲区内的记录 |
| `sm.save_trace(path)` | 将快照覆盖写入 UTF-8 JSON Lines 文件。不会序列化用户参数、共享字典和动作结果 |
| `replay_trace(path, speed=None)` | 迭代文件中的记录。默认立即读取，`speed=1` 按原间隔播放，`speed=2` 为两倍速，无需创建机器，不会调用硬件 |

`Transition` 包含自本机首次启动起的秒数 `timestamp`、转移前的叶子 `source`、目标叶子 `target`、触发事件 `event`、判定 `accepted`、补充原因 `reason` 以及源状态的驻留秒数 `elapsed`。`record.state` 对于拒绝记录返回源状态。直接切换的原因分别为 `switch` 和 `force`。普通转移的补充原因可为空。

记录反映核心是否接受了规则。若目标的进入回调随后抛错，机器仍会停机。同组守卫全部拒绝且没有其他匹配时记录一次拒绝。没有匹配规则的事件、启动、停止和动作内部重试不会额外产生转移记录。观测回调的普通异常会记入日志，后续订阅者仍可接收通知。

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
