# Easy-statemachine 文档

用状态表示机器人正在做什么，用事件决定下一步。低电量时，父状态可以让巡检中的任一步骤转入充电。回到巡检时，深历史可以恢复上次的叶子状态。

## 先跑通一个例子

- [Python 教程](python_tutorial.md)<br>
  用 pip 安装，试着发送事件、重试失败的动作，再回放巡检记录。<br>
  [查 Python API](python_api.md)
- [C++ 教程](cpp_tutorial.md)<br>
  用 CMake 链接核心库，在自己的主循环中处理事件和周期更新。<br>
  [查 C++ API](core_api.md)
- [ROS 2 教程](ros2_tutorial.md)<br>
  启动 Jazzy 演示节点，通过服务切换状态，再用本地桩模拟导航。<br>
  [查 ROS 2 接口](ros2_interface.md)

Python 和 C++ 可以独立使用。Python 示例对应 [PyPI 0.2.0](https://pypi.org/project/easy-statemachine/0.2.0/)，C++ 和 ROS 2 示例对应 [仓库 main 分支](https://github.com/dmouD/Easy-statemachine)。只有 ROS 2 教程需要 ROS 环境。

## 一次转移经过哪些步骤

假设当前状态是 `idle`，状态图中有一条 `start` 规则，目标为 `running`。同一过程在三个入口下的写法如下。ROS 2 列使用独立节点内置的事件名和状态名。

| 步骤 | Python | C++ | ROS 2 演示节点 |
|---|---|---|---|
| 启动 | `sm.start()` 或首次驱动 | `sm->start()` | 默认随节点启动 |
| 把事件放入队列 | `sm.post("start")` | `sm->postEvent("start")` | 向 `~/post_event` 发送 `ev.start` |
| 处理队列 | `sm.process_events()` | `sm->processEvents()` | 等待定时器驱动 |
| 核对结果 | `sm.state` 为 `"running"` | `sm->currentState()` 为 `"running"` | `~/get_status` 返回叶子 `working` |

Python 的 `sm.send("start")` 合并了入队和处理。需要周期更新或检查超时时，用 [`tick()` 驱动](how_to.md#选择驱动方式)。收到入队回执后状态仍未改变，可以按[事件排错步骤](how_to.md#事件没有改变状态)逐项检查。

## 按任务阅读

| 目标 | 从这里开始 |
|---|---|
| 把已有项目接到状态机 | [Python 主循环](python_tutorial.md#接入自己的程序) · [CMake 安装与链接](core_api.md#普通-c-项目接入) · [ROS 2 节点](ros2_tutorial.md#接入自己的节点) |
| 根据传感器读数选择分支 | [条件与备用规则](how_to.md#按条件选择分支) |
| 从充电前的检查步骤继续 | [历史模式对照实验](python_tutorial.md#回充后恢复巡检) · [C++ 父级规则](cpp_tutorial.md#恢复巡检) |
| 等待动作、超时后重试 | [分别设置两种超时](how_to.md#设置两种超时) · [后台巡检案例](python_tutorial.md#按剩余时间选择巡检任务) |
| 防止旧任务回调影响新状态 | [异步结果与切换](how_to.md#隔离旧任务的结果) · [抢占与执行世代](architecture.md) |
| 诊断一次意外转移 | [查看记录和状态图](how_to.md#查看状态与转移) · [ROS 2 端点](ros2_interface.md#端点速查) |

## 查类、函数和消息

知道接口名称时，可以直接搜索 `Machine.action`、`switchTaskAsync` 或 `PostEvent`。想比较几个名字相近的操作，请打开[跨语言接口索引](api.md)。

- [系统架构](architecture.md)解释事件匹配、状态退出顺序、队列与协作式抢占。
- [扩展开发](extension_guide.md)介绍黑板、异步回调、ROS 状态和自定义导出器。
- [构建与测试](development.md)包含本地验证命令和文档站预览方法。
