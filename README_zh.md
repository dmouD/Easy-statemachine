# Easy-statemachine

[English](README.md) · **简体中文**　｜　[在线文档](https://dmoud.github.io/Easy-statemachine/) · [接口索引](docs/api.md) · [PyPI](https://pypi.org/project/easy-statemachine/) · [Apache-2.0](LICENSE)

用分层状态机管理机器人任务。比如巡检时，`moving` 和 `inspecting` 共用父状态 `patrol` 的低电量处理逻辑。充电结束后，深历史可以让机器人从上次中断的步骤继续。

Python 和普通 C++ 应用都可以单独运行。需要通过话题、服务或动作接入 ROS 2 时，再构建 Jazzy 适配层。

| 开发环境 | 跟着做 | 查接口 | 看完整示例 |
|---|---|---|---|
| **Python 0.2.0** · CPython 3.10+ | [从第一个事件到巡检回放](docs/python_tutorial.md) | [Machine、回调与任务选择](docs/python_api.md) | [mission.py](easy_sm_python/examples/mission.py) |
| **C++14** · CMake 3.16+ | [编译、链接与编写主循环](docs/cpp_tutorial.md) | [核心库的 15 个头文件](docs/core_api.md#头文件索引) | [独立 CMake 工程](easy_sm_core/examples/standalone) |
| **ROS 2 Jazzy** · C++17 | [启动节点并发送事件](docs/ros2_tutorial.md) | [话题、服务、动作与适配器](docs/ros2_interface.md#端点速查) | [Nav2 巡检与本地桩](easy_sm_examples) |

[文档首页](docs/index.md) · [核心概念](docs/concepts.md) · [常见任务](docs/how_to.md) · [设计原理](docs/architecture.md) · [开发与测试](docs/development.md)

## Python 快速开始

匹配平台的 wheel 已包含 C++ 核心。用运行程序的同一个解释器安装。

```sh
python -m pip install --upgrade easy-statemachine
```

```python
from easy_sm import Machine

sm = Machine("idle", {"idle": {"start": "running"}})
sm.on("running", "finish", "idle")


@sm.enter("running")
def announce(ctx):
    """进入运行状态时读取本次事件的目标"""
    print(ctx.state, ctx.params["target"])


sm.send("start", target="A")
sm.post("finish")
print(sm.process_events())
```

依次输出 `running A` 和 `idle`。字典和 `on()` 定义转移，装饰器挂接行为。`send()` 会立即处理一批事件，`post()` 只入队。使用后台动作、超时或重试时，在主循环中定期调用 `tick()`。

从 0.1.0 升级后，可以试试 [条件转移](docs/python_api.md#条件转移)、[后台动作与超时](docs/python_api.md#后台动作与超时) 和 [离线回放](docs/python_api.md#实时观测与离线回放)。已有源码时，从仓库根目录运行 `python easy_sm_python/examples/mission.py`。

## C++ 快速开始

从仓库根目录编译[第一个程序](easy_sm_core/examples/standalone/main.cpp)，只需 C++14 编译器、CMake 和系统线程库。

```sh
cmake -S easy_sm_core/examples/standalone -B build/demo -DCMAKE_BUILD_TYPE=Release
cmake --build build/demo --config Release
```

运行 `./build/demo/easy_sm_demo`。使用 Visual Studio 生成器时运行 `.\build\demo\Release\easy_sm_demo.exe`。看到 `idle -> running` 表示程序已经完成入队和转移。

在自己的应用中，把 `easy_sm_core` 放入 `third_party/`，在定义了 `my_app` 的 `CMakeLists.txt` 中加入以下两行。

```cmake
add_subdirectory(third_party/easy_sm_core EXCLUDE_FROM_ALL)
target_link_libraries(my_app PRIVATE easy_sm_core::easy_sm_core)
```

在 `main.cpp` 中包含 `<easy_sm/core/builder.hpp>`。若已安装核心库，用 `find_package(easy_sm_core CONFIG REQUIRED)` 替换第一行。[接入指南](docs/core_api.md#普通-c-项目接入)包含安装前缀、手动链接与链接错误排查。

## ROS 2 快速开始

下面使用自带的演示状态机，无需 Nav2。两个终端都从仓库根目录开始。

**终端一**构建并运行独立节点。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to easy_sm_ros
source install/setup.bash
ros2 run easy_sm_ros sm_node
```

**终端二**投递事件，等下一次周期更新后查询叶子状态。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 service call /easy_sm_node/post_event easy_sm_msgs/srv/PostEvent "{event_id: 'ev.start', priority: 1, params: []}"
ros2 service call /easy_sm_node/get_status easy_sm_msgs/srv/GetStatus "{include_blackboard: false}"
```

`accepted: true` 说明事件已入队。默认节点从 `idle` 进入 `working` 后，状态查询会返回 `leaf_state: working`。[巡检演示](docs/ros2_tutorial.md#模拟巡检)使用另一组端点 `/patrol_demo_node/*`。

## 按问题查文档

| 我想知道 | 直达章节 |
|---|---|
| 收到事件后为什么还在原状态？ | [排查事件与驱动](docs/how_to.md#事件没有改变状态) |
| 怎样在低电量时中断，充完电从原步骤继续？ | [三种历史模式对比](docs/python_tutorial.md#回充后恢复巡检) |
| 如何限制一次动作和整个状态的用时？ | [超时与重试](docs/how_to.md#设置两种超时) |
| 怎样在 C++ 中切换任务并拿到结果？ | [切换请求与异步回执](docs/core_api.md#任务切换与回执) |
| 怎么查看状态图、事件和转移原因？ | [观测与导出](docs/how_to.md#查看状态与转移) |
| 怎样接入自定义状态或 ROS 2 Action？ | [扩展指南](docs/extension_guide.md) · [RosActionState](docs/ros2_interface.md#rosactionstate) |
