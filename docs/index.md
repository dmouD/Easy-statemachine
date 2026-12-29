# Easy-statemachine 文档

用**状态**表示机器人现在正在做什么（如待命 `idle`、移动 `moving`、充电 `charging`），用**事件**决定下一步去哪里。遇到低电量时，父状态可以让巡检中的任一步骤统一转入充电；充完电回到巡检时，深历史还能像“断点续传”一样直接接着刚才被打断的步骤继续。

> **第一次接触状态机？** 如果你对“复合状态”“叶子”“入队与驱动”“深历史”“执行世代”这些词还不太熟，建议先花 5 分钟浏览 **[核心概念与入门导读](concepts.md)**，再用下面的教程动手跑一遍。

## 先跑通一个例子

- [Python 教程](python_tutorial.md)<br>
  用 pip 安装，零编译体验事件跳转、断点续传、后台动作重试与离线回放。<br>
  [查 Python API](python_api.md)
- [C++ 教程](cpp_tutorial.md)<br>
  用 CMake 链接纯 C++14 核心库（零 ROS 依赖），在自己的主循环中驱动状态机。<br>
  [查 C++ API](core_api.md)
- [ROS 2 教程](ros2_tutorial.md)<br>
  启动 Jazzy 演示节点，用命令行服务和动作控制状态机，再用本地桩模拟 Nav2 导航。<br>
  [查 ROS 2 接口](ros2_interface.md)

Python 和 C++ 可以独立使用，**只有 ROS 2 教程需要安装 ROS 环境**。Python 示例对应 [PyPI 0.2.0](https://pypi.org/project/easy-statemachine/0.2.0/)，C++ 和 ROS 2 示例对应 [仓库 main 分支](https://github.com/dmouD/Easy-statemachine)。不确定选哪条路线？可以先看 [三条路线怎么选](concepts.md#三条路线怎么选)。

## 一次转移经过哪些步骤

新手最先要建立的直觉是：**“投递事件”和“执行跳转”是分开的两步**——就像把信投进信箱（入队），再由调度员拆信执行（驱动）。状态机不会偷偷自己开后台线程，只有你（或 ROS 2 桥接器的定时器）主动驱动时，状态才会切换。

假设当前状态是 `idle`，状态图中有一条 `start` 规则，目标为 `running`。同一过程在三个入口下的写法如下（ROS 2 列使用独立节点内置的事件名和状态名）：

| 步骤 | 这一步在做什么 | Python | C++ | ROS 2 演示节点 |
|---|---|---|---|---|
| 启动 | 进入初始状态，开始接收事件 | `sm.start()` 或首次驱动自动启动 | `sm->start()`（需显式调用） | 默认随节点启动 |
| 把事件放入队列 | 只“投信”进队列，此刻状态还没变 | `sm.post("start")` | `sm->postEvent("start")` | 向 `~/post_event` 发送 `ev.start` |
| 处理队列 | “拆信”并按规则退出旧状态、进入新状态 | `sm.process_events()` | `sm->processEvents()` | 等待 20 Hz 定时器自动驱动 |
| 核对结果 | 读取当前最里层的叶子状态 | `sm.state` 为 `"running"` | `sm->currentState()` 为 `"running"` | `~/get_status` 返回叶子 `working` |

Python 的 `sm.send("start")` 把“入队”和“处理”合在了一起，日常写脚本最省事。需要周期更新、后台动作或检查超时时，用 [`tick()` 驱动](how_to.md#选择驱动方式)。收到入队回执后状态仍未改变，可以按 [事件排错步骤](how_to.md#事件没有改变状态) 逐项检查。

## 按任务阅读

| 目标 | 从这里开始 |
|---|---|
| 零基础先搞懂核心术语和运行直觉 | [核心概念与入门导读](concepts.md) · [易混淆接口对照](api.md#易混淆接口对照) |
| 把已有项目接到状态机 | [Python 主循环](python_tutorial.md#接入自己的程序) · [CMake 安装与链接](core_api.md#普通-c-项目接入) · [ROS 2 节点](ros2_tutorial.md#接入自己的节点) |
| 搞清参数、共享数据与黑板该放哪里 | [数据放在哪里：参数、黑板与重置影响](how_to.md#数据放在哪里参数黑板与重置影响) |
| 根据传感器读数选择分支 | [条件与备用规则](how_to.md#按条件选择分支) |
| 从充电前的检查步骤继续 | [历史模式对照实验](python_tutorial.md#回充后恢复巡检) · [C++ 父级规则](cpp_tutorial.md#恢复巡检) |
| 等待动作、超时后重试 | [分别设置两种超时](how_to.md#设置两种超时) · [后台巡检案例](python_tutorial.md#按剩余时间选择巡检任务) |
| 选按事件流转还是直接切任务 / 抢占 | [事件流转 vs 直接切换](how_to.md#选择按事件流转还是直接切换任务) |
| 防止旧任务回调影响新状态 | [异步结果与切换](how_to.md#隔离旧任务的结果) · [抢占与执行世代](architecture.md) |
| 诊断一次意外转移 | [查看记录和状态图](how_to.md#查看状态与转移) · [ROS 2 端点](ros2_interface.md#端点速查) |

## 查类、函数和消息

知道接口名称时，可以直接在页面顶部搜索 `Machine.action`、`switchTaskAsync` 或 `PostEvent`。想比较几个名字相近的操作，请打开 [跨语言接口索引](api.md)。

- [系统架构](architecture.md) 解释事件匹配、状态退出顺序、队列与协作式抢占。
- [扩展开发](extension_guide.md) 介绍黑板、异步回调、ROS 状态和自定义导出器。
- [构建与测试](development.md) 包含本地验证命令和文档站预览方法。
