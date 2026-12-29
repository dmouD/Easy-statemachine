# Easy-statemachine

**English** · [简体中文](README_zh.md)　｜　[Documentation](https://dmoud.github.io/Easy-statemachine/) · [API index](docs/api.md) · [PyPI](https://pypi.org/project/easy-statemachine/) · [Apache-2.0](LICENSE)

Build hierarchical state machines for robot tasks. For example, `moving` and `inspecting` can share a low-battery transition on their parent state, `patrol`. After charging, deep history resumes the interrupted step.

Use Python or the standalone C++ core without ROS. Add the ROS 2 Jazzy adapter to expose topics, services and actions.

| Environment | Follow a tutorial | Look up an API | Open an example |
|---|---|---|---|
| **Python 0.2.0** · CPython 3.10+ | [First event to mission replay](docs/python_tutorial.md) | [Machine, callbacks and planning](docs/python_api.md) | [mission.py](easy_sm_python/examples/mission.py) |
| **C++14** · CMake 3.16+ | [Build, link and drive a machine](docs/cpp_tutorial.md) | [15 core headers](docs/core_api.md#头文件索引) | [Standalone CMake project](easy_sm_core/examples/standalone) |
| **ROS 2 Jazzy** · C++17 | [Start a node and send an event](docs/ros2_tutorial.md) | [Topics, services, actions and adapters](docs/ros2_interface.md#端点速查) | [Nav2 patrol with a local stub](easy_sm_examples) |

The [documentation](docs/index.md), [core concepts](docs/concepts.md), [how-to guides](docs/how_to.md), [architecture](docs/architecture.md) and [development guide](docs/development.md) are in Chinese. The [Python package guide](easy_sm_python/README.md) is in English.

## Python quick start

A compatible wheel includes the native engine. Use the same interpreter for installation and for running your script.

```sh
python -m pip install --upgrade easy-statemachine
```

```python
from easy_sm import Machine

sm = Machine("idle", {"idle": {"start": "running"}})
sm.on("running", "finish", "idle")


@sm.enter("running")
def announce(ctx):
    print(ctx.state, ctx.params["target"])


sm.send("start", target="A")
sm.post("finish")
print(sm.process_events())
```

Expect `running A` followed by `idle`. The dictionary and `on()` define transitions. The decorator runs a function on entry. `send()` processes a batch immediately, while `post()` queues an event. Call `tick()` periodically for background actions, timeouts and retries.

Upgrading from 0.1.0? Try [guards](docs/python_api.md#条件转移), [background actions](docs/python_api.md#后台动作与超时) and [trace replay](docs/python_api.md#实时观测与离线回放). From a source checkout, run `python easy_sm_python/examples/mission.py`.

## C++ quick start

Build the [standalone program](easy_sm_core/examples/standalone/main.cpp) from the repository root with CMake, a C++14 compiler and system threads.

```sh
cmake -S easy_sm_core/examples/standalone -B build/demo -DCMAKE_BUILD_TYPE=Release
cmake --build build/demo --config Release
```

Run `./build/demo/easy_sm_demo` or, with the Visual Studio generator, `.\build\demo\Release\easy_sm_demo.exe`. The output `idle -> running` confirms that the program queued and dispatched the event.

To embed the core, copy `easy_sm_core` into `third_party/`, then add these lines to your application's `CMakeLists.txt` after defining `my_app`.

```cmake
add_subdirectory(third_party/easy_sm_core EXCLUDE_FROM_ALL)
target_link_libraries(my_app PRIVATE easy_sm_core::easy_sm_core)
```

Include `<easy_sm/core/builder.hpp>` in `main.cpp`. For an installed core, replace the first line with `find_package(easy_sm_core CONFIG REQUIRED)`. The [integration guide](docs/core_api.md#普通-c-项目接入) covers install prefixes, manual linking and linker errors.

## ROS 2 quick start

The built-in state machine runs without Nav2. Open two terminals at the repository root.

**Terminal 1** builds and runs the demo node.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to easy_sm_ros
source install/setup.bash
ros2 run easy_sm_ros sm_node
```

**Terminal 2** posts an event and queries the active leaf after the next tick.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 service call /easy_sm_node/post_event easy_sm_msgs/srv/PostEvent "{event_id: 'ev.start', priority: 1, params: []}"
ros2 service call /easy_sm_node/get_status easy_sm_msgs/srv/GetStatus "{include_blackboard: false}"
```

`accepted: true` confirms the enqueue operation. Once the node moves from `idle` to `working`, the status response contains `leaf_state: working`. The [patrol demo](docs/ros2_tutorial.md#模拟巡检) uses a separate set of endpoints under `/patrol_demo_node/`.

## Common tasks

| Question | See |
|---|---|
| Why did my event leave the state unchanged? | [Check dispatch and matching](docs/how_to.md#事件没有改变状态) |
| How can I resume a patrol after charging? | [Compare three history modes](docs/python_tutorial.md#回充后恢复巡检) |
| How do I limit an attempt and the total time spent in a state? | [Timeouts and retries](docs/how_to.md#设置两种超时) |
| How do I get the outcome of a C++ task switch? | [Task switching and futures](docs/core_api.md#任务切换与回执) |
| How can I inspect the graph and trace transitions? | [Observation and export](docs/how_to.md#查看状态与转移) |
| How do I implement my own state or ROS 2 action? | [Extension guide](docs/extension_guide.md) · [RosActionState](docs/ros2_interface.md#rosactionstate) |
