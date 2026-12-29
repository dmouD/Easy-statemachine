# Python 分层状态机实战教程

机器人已经到达 A 点，拍完照片，正要复核时电量只剩 12%。它先去充电。充满后，程序该让它重新出发、再拍一次照片，还是直接接着复核？

本教程从两条转移规则开始，最后用同一段巡检流程跑出这三种结果。所有例子只模拟任务状态，在普通电脑上就能运行，无需 ROS 或机器人硬件。

[文档首页](https://dmoud.github.io/Easy-statemachine/) · [核心概念](https://dmoud.github.io/Easy-statemachine/concepts/) · [使用指南](https://dmoud.github.io/Easy-statemachine/how_to/) · [Python API](python_api.md)

**阅读路线**　[安装](#安装与自检) · [第一台状态机](#第一台状态机) · [混用三种写法](#混用三种写法) · [回调中的后续事件](#回调中的后续事件) · [回充后恢复巡检](#回充后恢复巡检) · [接入自己的程序](#接入自己的程序) · [调试与恢复](#调试与恢复) · [后台动作和回放](#按剩余时间选择巡检任务)

每个 Python 代码块都是独立的小程序，保存为 UTF-8 文件后运行即可。想先看完整案例，可以直接打开 [resume_patrol.py](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_python/examples/resume_patrol.py)。查方法签名、参数和限制时请看 [Python 接口参考](python_api.md)。

## 安装与自检

本教程用 [easy-statemachine 0.2.0](https://pypi.org/project/easy-statemachine/0.2.0/) 验证，建议使用标准 CPython 3.10 至 3.15。安装名是 `easy-statemachine`，代码里的导入名是 `easy_sm`。匹配系统和 Python 版本的 wheel 已经包含 C++ 核心。

在一个空目录中打开终端。如果已经在使用虚拟环境，直接跳到安装命令。

**Windows PowerShell**

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
```

**Linux 或 macOS**

```sh
python3 -m venv .venv
. .venv/bin/activate
```

**安装并确认版本**

```sh
python -m pip install "easy-statemachine==0.2.0"
python -c "from easy_sm import Machine; from importlib.metadata import version; print(version('easy-statemachine'))"
```

看到 `0.2.0` 表示当前解释器已经能加载原生扩展。若 PowerShell 限制激活脚本，可以把后续命令开头的 `python` 换成 `.\.venv\Scripts\python.exe`。不要把自己的脚本命名为 `easy_sm.py`，以免遮住安装好的包。

## 第一台状态机

**状态**描述程序当前在做什么，例如待命 `idle` 和移动 `moving`。**事件**描述刚刚发生了什么，例如出发 `go` 和到达 `arrived`。**转移规则**把它们连起来。读 `"idle": {"go": "moving"}` 时，可以念成“待命时收到出发指令，就进入移动状态”。

```mermaid
stateDiagram-v2
    [*] --> idle
    idle --> moving : go
    moving --> idle : arrived
```

把下面的程序保存为 `first.py`，执行 `python first.py`。

```python
from easy_sm import Machine

# 每一行的外层键是当前状态，内层是事件与目标状态的对应关系
rules = {
    "idle": {"go": "moving"},
    "moving": {"arrived": "idle"},
}
sm = Machine("idle", rules)  # 指定初始状态，暂不执行回调

print(sm.state)
sm.start()
print(sm.state)
print(sm.send("go"))
print(sm.send("go"))
print(sm.send("arrived"))
sm.stop()
```

**预期输出**

```text
None
idle
moving
moving
idle
```

构造完成时还没有活跃状态，所以第一行是 `None`。`start()` 进入初始状态。第一次 `go` 命中规则，第二次 `go` 到来时已经在 `moving`，这里没有对应规则，事件被消费，状态保持不变。

`send()` 返回这一批事件处理结束后的叶子状态名。叶子就是当前路径中最具体的状态。如果希望第一次发事件时自动启动，可以省略显式的 `start()`。

**动手改一处**　在 `moving` 的字典里加上 `"cancel": "idle"`，再把第二次 `send("go")` 换成 `send("cancel")`。第四行会变成 `idle`。最后一次 `arrived` 没有匹配规则，仍然输出 `idle`。

## 混用三种写法

现在给任务加上目标点和低电量回充。把固定的路线放进字典，用 `on(源状态, 事件, 目标状态)` 补充规则，用装饰器把动作挂到状态上。

**先把规则和回调全部注册好，再启动或投递事件。** 第一次 `post()` 也会自动启动，启动后再注册会报错。

保存为 `battery.py`，执行 `python battery.py`。

```python
from easy_sm import Machine

sm = Machine("idle", {"idle": {"go": "moving"}})  # 用字典描述主流程
sm.on("moving", "low", "charging")
sm.on("charging", "full", "idle")
sm.data["battery"] = 85  # 需要跨事件保存的电量


@sm.enter("moving")
def begin_move(ctx):
    """进入移动状态时，保存本次出发的目标"""
    ctx.data["target"] = ctx.params["target"]  # 留给后续更新使用
    print("出发", ctx.data["target"], ctx.params["speed"])


@sm.update("moving")
def check_battery(ctx):
    """每次更新时检查电量，必要时返回一个事件名"""
    print("检查", ctx.data["target"], ctx.data["battery"])
    if ctx.data["battery"] < 20:
        return "low"


@sm.exit("moving")
def end_move():
    """离开移动状态时执行一次，零参数回调也可以使用"""
    print("停止移动")


sm.post("go", target="A点", speed=1.5)
print("入队后", sm.state)
print("处理后", sm.process_events())
sm.tick()
sm.data["battery"] = 12  # 模拟传感器报告低电量
print("更新后", sm.tick())
print("充满后", sm.send("full"))
sm.stop()
```

**预期输出**

```text
入队后 idle
出发 A点 1.5
处理后 moving
检查 A点 85
检查 A点 12
停止移动
更新后 charging
充满后 idle
```

### 为什么第一次检查出现在“处理后”之后

| 调用 | 这一刻发生了什么 | 适用场景 |
|---|---|---|
| `post("go", ...)` | 首次调用时先启动，再把事件放进队列，此时还在 `idle` | 先收集输入，稍后统一处理 |
| `process_events()` | 消费队列，进入 `moving` 并执行进入回调。此时还没有检查电量 | 处理一批事件，跳过周期更新 |
| `tick()` | 先处理排队事件，再执行活跃状态的更新回调，最后处理更新产生的事件 | 接入定时器或主循环，执行周期检查 |
| `send("full")` | 入队并立即处理一批事件，执行对应的退出和进入回调 | 在当前线程发出指令并查看处理结果 |

`Machine` 不会自行启动定时器。只修改 `sm.data["battery"]` 不会触发检查。第一次 `tick()` 时电量为 85，更新函数运行到末尾，隐式返回 `None`，没有新事件。第二次 `tick()` 时电量为 12，更新函数返回事件名 `"low"`，再由 `sm.on("moving", "low", "charging")` 选出目标状态。

三个装饰器都使用同步函数。回调可以像 `end_move()` 一样不接收参数，也可以像 `begin_move(ctx)` 一样接收一个上下文对象，读取这次事件和机器的数据。

### 为什么需要两种字典

- `ctx.params` 只携带这次事件的参数，就像随单次指令附带的“临时纸条”。`go` 触发进入回调时可以读取目标和速度；周期更新没有触发事件，此时 `ctx.event` 是 `None`，`ctx.params` 是空字典。
- `ctx.data` 和 `sm.data` 指向同一个字典，就像整台机器共用的“公共白板”。进入时把目标保存进去，此后的更新和其他状态都能读取它；每台机器有自己的字典，且 `stop()` 和 `reset()` 都不会自动清空它。

### 哪类代码该写进哪个函数？

| 写法 | 什么时候跑 | 应该放什么 | 注意事项 |
|---|---|---|---|
| `@sm.enter` / `@sm.exit` | 进门 / 出门各跑一次 | 记参数、清零计数、发停车指令 | 不要在这里长时间 `sleep` 或递归调 `send()`/`tick()` |
| `@sm.update` | 每次 `tick()` 跑一次 | 快速读传感器/电量，满足条件就 `return "事件名"` | 必须快速返回；耗时任务别堵在这里 |
| `on(..., guard=...)` | 匹配规则前判定是否放行 | 瞬间只读判断（返回 `True`/`False`） | 不要在守卫里修改硬件状态 |
| `@sm.action`（见文末案例） | 进入状态后在后台工作线程执行 | 拍照识别、网络请求、慢速 I/O（支持 `async def`、重试与超时） | 需靠 `tick()` 收取结果，同步任务应检查 `ctx.cancelled` |

如果规则来自表格，也可以写成 `Machine("idle", [("idle", "go", "moving")])`。字典、三元组和 `on()` 最终使用同一张转移表，同一对源状态和事件只能有一条无条件规则。需要根据传入参数选择不同目标时，可以用本教程末尾的 `guard=`。

## 回调中的后续事件

假设机器人到达后先检查是否有照片。有照片就复核，否则补拍。这里要在处理 `arrived` 的过程中产生第二个事件，可以用 `ctx.post()`。

保存为 `check_photo.py`，执行 `python check_photo.py`。

```python
from easy_sm import Machine

# 检查阶段可以根据输入选择两条不同的路径
rules = {
    "moving": {"arrived": "checking"},
    "checking": {"ready": "review", "missing": "capture"},
}
sm = Machine("moving", rules)  # 本例从移动途中开始


@sm.enter("checking")
def inspect_input(ctx):
    """根据到达事件的参数排队，等本次进入动作结束后再转移"""
    print("进入", ctx.state)
    ctx.post("ready" if ctx.params.get("has_photo") else "missing")


print("最终", sm.send("arrived", has_photo=True))
sm.stop()
```

**预期输出**

```text
进入 checking
最终 review
```

这里只调用了一次 `send()`，实际走过了 `moving → checking → review`。只要本批次还有处理额度，`send()` 和 `process_events()` 都可以继续消费回调刚刚投递的事件。把 `True` 换成 `False` 后，最后一行会变成 `最终 capture`。

- 在 `enter` 和 `exit` 中，普通返回值会被忽略。要发后续事件，在机器运行时使用 `ctx.post()`。离开回调后，保存下来的 `ctx` 不能继续投递。
- 在 `update` 中，直接返回事件名通常更合适。返回的事件带有本次进入状态的编号 `ctx.epoch`。即使同名状态稍后重新进入，核心也会丢弃上次进入产生的过期结果。`ctx.post()` 投递的是普通事件。
- 回调执行时不要递归调用 `send()` 或 `tick()`。要确认正在执行哪个状态的回调，用 `ctx.state`。进入过程中，`sm.state` 可能还显示上一次已完成的转移结果。

## 回充后恢复巡检

前面的例子把移动、拍照和复核当作独立状态。现在把它们放在共同的父状态 `patrol` 下。这样只需在父状态检查一次电量，并声明一条 `low` 规则，就能覆盖所有巡检阶段。

```mermaid
stateDiagram-v2
    [*] --> idle
    idle --> patrol : start
    state patrol {
        [*] --> moving
        moving --> inspecting : arrived
        state inspecting {
            [*] --> capture
            capture --> review : captured
        }
    }
    patrol --> charging : low
    charging --> patrol : full
```

图中的黑点表示默认入口。先看一次正常巡检，再考虑回充时从哪里继续。

| 触发操作 | 处理完成后的 `robot.state` | 解释 |
|---|---|---|
| `send("start", target="A点")` | `patrol/moving` | 首次进入巡检，先移动 |
| `send("arrived")` | `patrol/inspecting/capture` | 到达后进入检查，先拍照 |
| `send("captured")` | `patrol/inspecting/review` | 照片已准备好，开始复核 |
| 电量降到 12 后执行 `tick()` | `charging` | 父状态的更新产生 `low` |
| 电量恢复后执行 `send("full")` | 由历史模式决定 | 目标写成父状态 `patrol`，由核心选择恢复位置 |

### 读懂三项配置

- `$states` 列出这个父状态的直接子状态。即使 `review` 没有自己的转移，也要写成 `"review": {}`。
- `$initial` 指定没有可用历史时先进入哪个直接子状态。这里 `patrol` 从 `moving` 开始，`inspecting` 从 `capture` 开始。
- `$history` 决定重新进入父状态时恢复多深。实验只改变 `patrol` 的历史模式，`inspecting` 始终使用默认值 `"none"`。

在复核阶段，`robot.path` 是 `["patrol", "patrol/inspecting", "patrol/inspecting/review"]`。每一项都是完整名称，最后一项就是 `robot.state`。注册复核回调要用 `@robot.enter("patrol/inspecting/review")`。转移表里的同级目标则可以直接写 `"review"`。

### 只改变历史模式

保存为 `resume_patrol.py`，执行 `python resume_patrol.py`。已有仓库源码的读者也可以直接在仓库根目录执行 `python easy_sm_python/examples/resume_patrol.py`。

```python
"""对比三种历史模式下，机器人回充后继续执行的巡检步骤"""

from easy_sm import Context, Machine


def create_robot(history: str) -> Machine:
    """为一次实验创建独立的巡检状态机"""
    # 外层负责移动和检查，内层负责拍照和复核
    rules = {
        "idle": {"start": "patrol"},
        "patrol": {
            "$initial": "moving",
            "$history": history,
            "$states": {
                "moving": {"arrived": "inspecting"},
                "inspecting": {
                    "$initial": "capture",
                    "$states": {
                        "capture": {"captured": "review"},
                        "review": {},
                    },
                },
            },
            "low": "charging",
        },
        "charging": {"full": "patrol"},
    }
    robot = Machine("idle", rules)  # 初始状态为待命
    robot.data["battery"] = 85  # 当前电量百分比

    @robot.enter("patrol")
    def remember_target(ctx: Context) -> None:
        """首次出发时记录目标，回充后沿用原目标"""
        if "target" in ctx.params:
            ctx.data["target"] = ctx.params["target"]  # 保存本次巡检的目标

    @robot.update("patrol")
    def check_battery(ctx: Context) -> str | None:
        """在所有巡检阶段共用一条低电量判断"""
        if ctx.data["battery"] < 20:
            return "low"
        return None

    return robot


def main() -> None:
    """让三台机器在同一阶段中断，比较充电结束后的状态"""
    for mode in ("none", "shallow", "deep"):
        robot = create_robot(mode)  # 本轮只改变历史模式
        robot.send("start", target="A点")
        robot.send("arrived")
        robot.send("captured")
        assert robot.state == "patrol/inspecting/review"

        robot.data["battery"] = 12  # 模拟复核时电量不足
        robot.tick()
        assert robot.state == "charging"

        robot.data["battery"] = 100  # 模拟充电完成
        robot.send("full")
        print(mode, robot.data["target"], robot.state)
        robot.stop()


if __name__ == "__main__":
    main()
```

**预期输出**

```text
none A点 patrol/moving
shallow A点 patrol/inspecting/capture
deep A点 patrol/inspecting/review
```

| 模式 | `patrol` 记住了什么 | 为什么得到这一行 |
|---|---|---|
| `none` | 不记录上次的子状态 | 从默认子状态 `moving` 重新出发 |
| `shallow` | 直接子状态 `inspecting` | 恢复到检查阶段，再按它的默认入口重新拍照 |
| `deep` | 包含 `inspecting/review` 的整条路径 | 直接回到复核阶段 |

三个结果都保留了 A 点，因为目标保存在 `data` 中。返回巡检时，进入回调收到的是 `full` 事件，参数里没有 `target`。所以 `remember_target` 仅在参数存在时才更新目标。

**历史恢复的是状态路径。** 重新进入的状态仍会执行 `enter`。例如恢复到 `review` 时，进入顺序是 `patrol → inspecting → review`。如果复核依赖一张照片，需要由业务代码保存照片或文件路径。进程重启后要继续任务，还需自行保存和加载进度。

### 一条父级规则如何处理低电量

每次更新从父到子执行。处理事件时，核心先检查源为 `"*"` 的全局规则，再从当前叶子向父级查找。因为 `review` 和 `inspecting` 都没有声明 `low`，最终匹配了 `patrol` 的规则。离开巡检时，退出顺序从子到父。

如果只允许在巡检过程中暂停，在 `create_robot()` 返回前添加 `robot.on("patrol", "pause", "paused")` 和 `robot.on("paused", "resume", "patrol")`。这样移动、拍照和复核都能暂停，待命和充电则不受影响。

把第一条规则的源状态改成 `"*"` 会扩大适用范围，连充电时收到 `pause` 都能进入暂停。全局规则在**匹配同一个事件**时优先，仍需等该事件出队，无法中断正在执行的回调。

## 接入自己的程序

### 一个线程驱动，其他线程投递

相机或导航线程有结果时，可以用 `sm.post()` 交给主线程。让主线程先调用 `start()`，否则第一次 `post()` 可能在投递线程中执行初始状态的进入回调。

保存为 `worker.py`，执行 `python worker.py`。

```python
from concurrent.futures import ThreadPoolExecutor

from easy_sm import Machine

sm = Machine("moving", {"moving": {"arrived": "inspecting"}})  # 由主线程驱动


@sm.enter("inspecting")
def begin_inspection(ctx):
    """在驱动线程读取工作线程提交的结果"""
    print("开始检查", ctx.params["target"])


def report_arrival():
    """工作线程只投递到达事件"""
    sm.post("arrived", target="A点")


sm.start()
with ThreadPoolExecutor(max_workers=1) as pool:
    pool.submit(report_arrival).result()

print("处理前", sm.state)
sm.tick()
print("处理后", sm.state)
sm.stop()
```

**预期输出**

```text
处理前 moving
开始检查 A点
处理后 inspecting
```

示例等待工作线程完成投递，方便观察处理前的状态。实际程序可以在定时器里调用 `tick()`，没有周期更新需求时也可以在收到通知后调用 `process_events()`。耗时任务放到回调之外。关闭程序时先结束事件来源，再 `stop()`，避免迟到的 `post()` 把机器重新启动。

普通事件队列默认最多容纳 256 条事件。持续产生事件时，一次 `send()` 或 `process_events()` 最多处理 `max_queue_size` 条。`tick()` 在更新前后各最多处理 64 条。剩余事件要等后续驱动。生产者长期比消费者快时，可以合并重复的进度通知，并为队列满的情况安排重试或记录。

### 选择继续、切换还是重来

下面沿用 [`battery.py`](#混用三种写法) 的规则。把想尝试的操作放在最后一行 `sm.stop()` 之前，每次从头运行。这样每次实验都从充满电后的 `idle` 开始。

| 需求 | 做法 | 需要留意 |
|---|---|---|
| 按规则出发 | `sm.send("go", target="B点", speed=1.0)` | 命中转移规则后进入 `moving`，进入回调会读取目标和速度 |
| 由调度器指定目标 | `sm.switch("charging")` | 使用高优先级的协作式任务切换，目标必须已声明 |
| 要求强制直接切换 | `sm.force("charging")` | 使用最高优先级，队列已满时可能挤出较低优先级事件 |
| 收尾并保留历史 | `sm.stop()` | 退出当前状态并清空队列，再次启动从配置的初始状态进入，重返复合状态时可使用历史 |
| 放弃已有进度 | `sm.reset()` | 停止并清除历史。需要清空共享数据时另行调用 `sm.data.clear()`，再补齐必要初值 |

两种直接切换都比普通事件优先，但不会清空全部普通事件。试着在 `idle` 先执行 `sm.post("full")`，再执行 `print(sm.switch("charging"))`。结果是 `idle`，因为机器先切到 `charging`，随即处理排队的 `full` 回到待命。调用方应检查返回的最终状态。

`stop()` 和 `reset()` 后 `sm.state` 都是 `None`，`sm.path` 都是 `[]`，已有声明仍然固定。要换一套规则，请重新创建 `Machine`。

## 调试与恢复

### 先看规则，再看输入

`sm.graph()` 返回 Mermaid 文本，`sm.graph("dot")` 返回 Graphviz DOT 文本。启动前可以预览，不会执行用户回调或冻结声明。运行中导出还能看到活跃状态。需要把图留给同事时，使用 `Path("robot.mmd").write_text(sm.graph(), encoding="utf-8")`，并先从 `pathlib` 导入 `Path`。

下一段故意漏传一次目标。保存为 `diagnose.py`，执行 `python diagnose.py`。

```python
from easy_sm import Machine

sm = Machine("idle")  # 先创建机器，再逐条注册规则
sm.on("idle", "go", "moving")
print(sm.graph().splitlines()[0])


@sm.enter("moving")
def read_target(ctx):
    """缺少目标时抛出原始的键错误"""
    print("目标", ctx.params["target"])


try:
    sm.send("go")
except KeyError as error:
    print("缺少参数", error.args[0])
    print("停机后", sm.running, sm.state)

sm.reset()
sm.send("go", target="A点")
print("恢复后", sm.state)
sm.stop()
```

**预期输出**

```text
stateDiagram-v2
缺少参数 target
停机后 False None
目标 A点
恢复后 moving
```

回调抛出异常后，绑定层会让核心停止，跳过本次后续用户回调，并把原始异常交给驱动调用方。已经写入的数据和业务操作不会自动回滚。示例选择 `reset()` 清除历史，再用补齐参数的新事件启动。实际项目应先确认业务操作能否安全重试。

### 按现象排查

| 现象 | 先检查哪里 | 处理办法 |
|---|---|---|
| `ModuleNotFoundError: No module named 'easy_sm'` | 运行脚本的 Python 是否和安装时相同 | 用 `python -m pip show easy-statemachine` 检查安装位置，再用 `python -c "import sys; print(sys.executable)"` 核对解释器 |
| 注册时报 `Duplicate transition` | 三元组、`on()` 或混用写法中是否重复注册 | 同组条件用 `guard=` 按顺序注册，只保留一条无条件规则并放在最后 |
| 字典里的规则意外消失 | 同一层是否写了两次同名的键 | Python 会在构造字典时保留最后一个值，状态机看不到被覆盖的部分。把同一状态的事件合到一起 |
| 注册时报 `before starting` | 是否已经调用了 `post()`、`send()`、`tick()` 或 `start()` | 把声明移到首次驱动之前，或重新构造机器 |
| `post()` 之后没动 | 事件是否还在排队 | 调用 `process_events()` 或 `tick()` |
| `send()` 之后没动 | 查看 `sm.path` 和 `sm.graph()`，核对实际事件名 | 检查源状态、目标路径及是否有同名全局规则 |
| 回调报 `already being driven` | 是否在回调中再次调用驱动方法 | 使用 `ctx.post()` 或从更新回调返回事件名 |
| 报 `QueueFull` | 事件生产速度是否超过处理速度 | 检查循环投递、缩短回调、增加驱动频率 |

## 按剩余时间选择巡检任务

0.2.0 可以把耗时操作放到后台，让主线程继续检查事件和超时。这个例子把前面几节连在一起，先选任务，再处理丢帧，最后检查结果并回放决策。只要安装了本节使用的版本，就可以在普通电脑上运行。

假设还剩 12 秒，返程必须留 3 秒，速度是每秒 1 米。近处目标需要 3 秒移动和 2 秒识别，远处目标要 12 秒移动和 4 秒识别。即使远处收益更高，这轮也只来得及检查近处。这里的收益是示例参数，业务可以换成自己的评分方式。

> **三秒看懂本例里的 3 个新机制**：
>
> - **`choose_task(...)` 怎么挑任务？** 先算可用预算 `remaining - reserve`（本例 `12 - 3 = 9` 秒）和每个任务的总耗时 `cost = duration + distance / speed`（`near` 要 5 秒，`far` 要 16 秒）；筛掉超出预算的后，默认挑“每秒收益 `reward / cost`”最高的任务，全来不及就返回 `None`。
> - **`@sm.action(..., timeout=3, retries=1)` 怎么算重试？** `retries=1` 表示“首次执行 + 重试 1 次 = 最多跑 2 次”；单次正常返回即成功，**抛出异常或超时才会触发重试**。
> - **两个超时各管什么？** `action(timeout=3)` 限制单次识别耗时，`sm.timeout("scan", 8, "expired")` 限制整段 `scan` 状态的驻留总时长（含重试等待）。

把程序保存为 `mission.py` 后执行 `python mission.py`。仓库内的 [完整脚本](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_python/examples/mission.py) 与下面的代码一致。

```python
"""用模拟巡检演示任务选择、后台重试、条件转移和离线回放"""

import asyncio
import time
from pathlib import Path
from tempfile import TemporaryDirectory

from easy_sm import ActionContext, Machine, Task, Transition, choose_task, replay_trace


def main() -> None:
    """优先检查时间预算内的目标，只有识别结果可信时才确认完成"""
    # 预留返程时间后，远处目标超出本轮预算
    tasks = (
        Task("near", duration=2, distance=3, reward=5),
        Task("far", duration=4, distance=12, reward=20),
    )
    sm = Machine("plan", trace_capacity=32)  # 最多保留最近三十二条转移
    sm.on("plan", "near", "scan").on("plan", "far", "travel")
    sm.on("plan", "skip", "return")
    sm.on("scan", "failed", "return").on("scan", "expired", "return")
    sm.timeout("scan", 8, "expired")

    @sm.update("plan")
    def plan() -> str:
        """选择下一步事件，预算不足时直接返程"""
        return choose_task(tasks, remaining=12, speed=1, reserve=3) or "skip"

    @sm.action("scan", success="seen", timeout=3, retries=1, retry_delay=0.01)
    async def scan(ctx: ActionContext) -> float:
        """第一次模拟丢帧，第二次返回识别置信度"""
        await asyncio.sleep(0.01)
        if ctx.attempt == 1:
            raise TimeoutError("模拟相机丢帧")
        return 0.96

    def confident() -> bool:
        """只允许本次已经结算并通过阈值检查的结果进入完成状态"""
        result = sm.action_result("scan")  # 驱动线程读取工作线程交回的结果
        return result is not None and result.ok and result.value >= 0.9

    sm.on("scan", "seen", "done", guard=confident)
    sm.on("scan", "seen", "return")

    @sm.observe
    def report(record: Transition) -> None:
        """按实际转移顺序打印每次决策"""
        print(record.source, record.event, record.state)

    try:
        while sm.tick() in ("plan", "scan"):
            time.sleep(0.005)
        result = sm.action_result("scan")  # 最后一次尝试的结果
        print("尝试次数", result.attempt if result else 0)
        print("最终状态", sm.status().state)
    finally:
        sm.stop()

    with TemporaryDirectory() as folder:
        path = Path(folder) / "mission.jsonl"  # 示例结束时自动清理日志
        sm.save_trace(path)
        print("回放", [record.state for record in replay_trace(path)])


if __name__ == "__main__":
    main()
```

**预期输出**

```text
plan near scan
scan seen done
尝试次数 2
最终状态 done
回放 ['scan', 'done']
```

### 为什么有两次尝试，却只有一次进入扫描状态

1. `choose_task()` 返回事件名 `near`。更新回调把它交给状态机，机器进入 `scan`。
2. 第一次识别抛出异常。配置了 `retries=1`，下一次尝试仍属于同一次进入，`attempt` 变为 2。重试期间主线程继续 `tick()`。
3. 第二次返回 0.96，驱动线程收到 `seen`。第一条同名规则的守卫返回真，目标是 `done`。把置信度改为 0.5 后，再运行一次就会走最后的无条件规则，进入 `return`。
4. `sm.timeout("scan", 8, "expired")` 限制整段扫描的驻留时间。动作自己的 `timeout=3` 只限制单次尝试。实际触发点取决于下一次 `tick()`。
5. 记录只包含转移判定，重试本身没有切换状态。要查看重试次数可用 `action_result()`。回放不会再启动扫描。

**如何接入真实设备**　先为相机或导航 SDK 设置自身的等待上限。普通后台函数可以检查 `ctx.cancelled`，或通过 `ctx.cancel_event.wait(等待秒数)` 在取消时提前醒来。退出状态会请求取消，已经发给硬件的命令仍要通过对应 SDK 清理。不同状态若共用一个执行器，应由控制模块保证命令互斥。

示例用临时目录保存并立即回放。需要赛后分析时，把最后的临时目录代码改为 `sm.save_trace("mission.jsonl")`，在另一进程中导入 `replay_trace` 并遍历 `replay_trace("mission.jsonl", speed=2)` 就可以双倍速度查看。缓冲区满时会覆盖最早的记录。想保留整场转移，可以通过 `@sm.observe` 把每条记录交给独立的写入线程。

## 继续练习

1. 将 `resume_patrol.py` 的电量从 12 改为 20，保留 `< 20` 的判断。哪条断言会先失败？如果 20 也需要回充，该改哪里？
2. 为 `review` 增加一条 `"retry": "capture"` 规则。深历史恢复后发送 `retry`，机器会进入哪个状态？
3. 打开 [单层巡检示例](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_python/examples/patrol.py)，把 `"deep"` 换成 `"shallow"`。两次输出有什么不同？

<details>
<summary>运行后展开核对结果</summary>

1. `assert robot.state == "charging"` 会失败。电量恰好为 20 时不会产生 `low`，机器人仍在复核。若 20 也要回充，把判断改为 `<= 20`。
2. 把 `"review": {}` 改成 `"review": {"retry": "capture"}`。在 `robot.send("full")` 之后，仅当 `mode == "deep"` 时执行 `robot.send("retry")`。同级目标 `capture` 会解析为 `patrol/inspecting/capture`。
3. 两次输出相同。单层示例里的 `inspecting` 本身就是叶子，记住直接子状态就能恢复全部路径。主案例在它下面又分了拍照和复核两步，所以两种历史模式才会产生不同结果。

</details>

更多细节见 [Python 接口参考](python_api.md)。如果需要确认 Python 调用如何进入 C++ 引擎，可阅读仓库中的 [核心接口映射](https://github.com/dmouD/Easy-statemachine/blob/main/docs/core_api.md#从-python-使用核心)。
