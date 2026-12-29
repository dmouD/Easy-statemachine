# Easy-statemachine 的 Python 接口

第一次使用请先看 [Python 分层状态机实战教程](python_tutorial.md)。教程提供六个可以单独运行的程序和预期输出，包含 [浅历史与深历史的对比实验](python_tutorial.md#回充后恢复巡检)。

发行包叫 `easy-statemachine`，导入时写 `from easy_sm import Machine`。Python 负责整理声明、业务数据和回调，C++14 核心负责分层状态、历史、事件队列和任务切换。无需 ROS、colcon 或后台线程。

## 安装

选择与你的环境相符的方式。建议先创建虚拟环境，并始终用同一个 Python 解释器运行 pip 和应用。

| 使用场景 | 命令 |
|---|---|
| 从 PyPI 安装已发布版本 | `python -m pip install easy-statemachine` |
| 从仓库根目录编译安装 | `python -m pip install .` |
| 从本地二进制包安装，例如 Windows x64 的 CPython 3.12 | `python -m pip install dist/easy_statemachine-0.1.0-cp312-cp312-win_amd64.whl` |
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

- `Machine(initial, transitions=None, *, max_queue_size=256)` 只准备声明。首次启动前可继续添加规则或回调。首次启动后声明固定，停止和重置都不会解锁声明。
- 顶层初始状态、转移两端和装饰器指定的顶层状态会自动登记。只有源状态能写 `"*"`，全局转移优先，其余事件从活跃叶子依次向父级匹配。未匹配的事件会被消费。
- 每个源状态与事件组合只能注册一次。状态名保留 `root`、`*`、以 `$` 开头的名称及路径分隔符 `/`。事件名不能以 `$` 或 `__sm.` 开头。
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

回调和驱动在同一线程同步执行。并发或递归调用 `send`、`tick` 等驱动方法会抛出 `RuntimeError`。其他线程需要提交事件时，先在驱动线程启动机器，再使用 `sm.post()`。不要在停止或重置触发的退出回调中提交事件。对共享数据的跨线程复合读写由应用自行同步。

回调抛错时，绑定层请求核心停止，跳过本次后续用户回调，并把原始异常交还调用方。已完成的业务操作不会自动回滚。依赖退出回调来清理资源的应用应显式调用 `stop()`，对象被回收时不会调用用户退出函数。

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
