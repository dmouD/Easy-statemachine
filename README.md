# Easy-statemachine

> **English** | [简体中文](README_zh.md)

A production-grade C++ Hierarchical State Machine (HSM) library for robotic multi-task switching and complex behavior orchestration. It provides a **zero-ROS pure C++14 core engine** decoupled from a **compositional ROS 2 Jazzy adapter layer**, designed for autonomous driving, mobile navigation, manipulation scheduling, and multi-task autonomous systems.

## Python quick start

The [hands-on Python tutorial](docs/python_tutorial.md) (in Chinese) walks through seven runnable examples, from sending an event to replaying a mission.

Use CPython 3.10 or later. Run `python -m pip install --upgrade easy-statemachine` to install from PyPI. A matching wheel includes the native core and requires no ROS installation. To build from source, run `python -m pip install .` from the repository root with a C++14 compiler.

```python
from easy_sm import Machine

sm = Machine("idle", {"idle": {"go": "moving"}})
sm.on("moving", "stop", "idle")

@sm.enter("moving")
def move(ctx):
    print(ctx.params["target"])

sm.send("go", target="A")
assert sm.state == "moving"
```

You can mix a transition table, `on()` calls and lifecycle decorators. From a source checkout, run `python easy_sm_python/examples/resume_patrol.py` to compare history modes. See the [Python package guide](easy_sm_python/README.md) for more.

Python 0.2.0 adds guards, background actions, timeouts and retries, live observation, JSON Lines replay and task selection. Run `python easy_sm_python/examples/mission.py` to [choose a target, retry a dropped frame and replay the decisions](easy_sm_python/examples/mission.py).

---

## Key Features

- **Hierarchical State Machine (HSM) with Exact LCA Semantics**
  - Supports arbitrarily nested composite states via a flat state node map and an active frame stack (`ActiveFrame`)
  - Strictly distinguishes `External`, `Internal`, and `Local` transition semantics, with `None`, `Shallow`, and `Deep` history restoration (including live active-subpath capture)
  - Supports global wildcard override rules (`from == "*"`) and bottom-up event bubbling along the active state stack
- **Run-to-Completion (RTC) Serial Execution & Hybrid Drive**
  - Supports both periodic hybrid driving (`tick()`) and pure event-driven execution (`processEvents()` + `WakeupCallback`)
  - Bounded 4-level priority event queue (`Low` / `Normal` / `High` / `Critical`) with strict FIFO ordering within each priority; `Critical` emergency-stop events evict lower-priority entries when full and are never dropped
  - Built-in `LifecycleStepGuard` reentrancy protection so state callbacks can safely trigger `postEvent`, `stop`, and `reset`
- **Two-Phase Cooperative Preemption & Execution Epoch Isolation**
  - Three task-switching policies (`RejectIfBusy`, `Graceful`, `ForceImmediate`) paired with thread-safe `CancelToken` signaling, non-blocking `PreemptAck::AsyncCleanup` teardown, and `preempt_timeout` fallback
  - Globally monotonic `ExecutionEpoch` verified twice in `postEventIfCurrent` (at enqueue and immediately before dequeue execution), eliminating stale asynchronous callback interference
  - `switchTaskAsync` returns `std::future<ErrorCode>` with guaranteed fulfillment (never throws `broken_promise` on stop, reset, eviction, or forced override)
- **Pure C++14 Core & Scoped Blackboard**
  - `easy_sm_core` strictly targets `cxx_std_14` with zero ROS dependencies and standalone CMake support
  - `Blackboard` provides C++14 type-safe storage, hierarchical parent-child shadowing scopes, key change subscriptions, and custom debug serializers
  - Rich extensibility hooks and topology export: `IStateMachineObserver`, `ITransitionInterceptor`, `TaskRegistry`, `IConfigLoader`, and `MermaidExporter` / `DotExporter`
- **Non-Intrusive Compositional ROS 2 Jazzy Integration**
  - `easy_sm_ros` unifies `rclcpp::Node` and `rclcpp_lifecycle::LifecycleNode` through `RosNodeInterfaces` without forcing inheritance
  - Provides `RosClock` (`use_sim_time` support with monotonic high-water-mark protection), `RosLogger`, `RosActionState<ActionT>`, `RosServiceState<SrvT>`, `RosStateMachineBridge`, and ready-to-run `sm_node`

---

## Layered Architecture

```mermaid
flowchart TB
    EX["easy_sm_examples<br/>(C++17 / ROS 2 Jazzy + nav2_msgs Patrol & Preemption Demo)"]
    ROS["easy_sm_ros<br/>(C++14-style API / ROS 2 Jazzy C++17 Compositional Adapter)"]
    MSGS["easy_sm_msgs<br/>(Pure ROS 2 IDL Package: 4 msg / 4 srv / 1 action)"]
    CORE["easy_sm_core<br/>(Pure C++14 State Machine Core / Zero ROS Dependencies)"]

    EX --> ROS
    EX --> MSGS
    EX --> CORE
    ROS --> MSGS
    ROS --> CORE
```

- **`easy_sm_core`**: Zero-ROS pure C++14 library (CMake target: `easy_sm_core::easy_sm_core`) implementing the HSM engine, priority queue, two-phase preemption, scoped blackboard, fluent builder, and graph exporters.
- **`easy_sm_msgs`**: Pure ROS 2 IDL package (zero C++ implementation code) defining standard topics, services, and actions for status inspection, event injection, task switching, and asynchronous task execution.
- **`easy_sm_ros`**: Compositional ROS 2 adapter (CMake target: `easy_sm_ros::easy_sm_ros` and standalone executable `sm_node`) bridging ROS clock/logging, cancellable Action/Service states, `CallbackGroup` isolation, and `LifecycleNode` hooks.
- **`easy_sm_examples`**: Production-style reference package demonstrating a 3-level `patrol` / `charging` / `estop` deep-history HSM integrated with `RosActionState<nav2_msgs::action::NavigateToPose>` and a local Nav2 stub server.

---

## Repository Layout

```text
Easy-statemachine/
├── AGENT.md                        # Coding style & Chinese comment conventions
├── PROJECT.md                      # Architecture, package boundaries & interface contracts
├── README.md                       # Project overview & quick start (English)
├── README_zh.md                    # Project overview & quick start (Simplified Chinese)
├── pyproject.toml                  # Python package and wheel build settings
├── easy_sm_python/                 # Native bindings, Python API, examples and tests
├── docs/                           # Architecture & API documentation
│   ├── architecture.md             # System architecture, HSM/LCA, RTC concurrency & preemption protocol
│   ├── core_api.md                 # easy_sm_core pure C++14 public API specification
│   ├── python_tutorial.md          # Hands-on Python tutorial with runnable examples
│   ├── python_api.md               # Python installation, callbacks and releases
│   ├── ros2_interface.md           # easy_sm_msgs IDL & easy_sm_ros integration specification
│   └── extension_guide.md          # Task authoring, extensions, example walkthrough & style guide
├── easy_sm_core/                   # Pure C++14 state machine core package
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── cmake/
│   ├── examples/standalone/        # Standalone C++ application
│   ├── include/easy_sm/core/       # 15 public C++14 headers
│   ├── src/                        # 11 core implementation sources
│   └── test/                       # GTest unit test suites
├── easy_sm_msgs/                   # Pure ROS 2 IDL package
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── msg/                        # KeyValue, StateInfo, TransitionEvent, StateMachineStatus
│   ├── srv/                        # PostEvent, SwitchTask, GetStatus, ListStates
│   └── action/                     # ExecuteTask
├── easy_sm_ros/                    # Compositional ROS 2 adapter package
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── include/easy_sm_ros/        # 8 public adapter headers
│   ├── src/                        # Bridge, clock, logger & sm_node sources
│   └── test/                       # test_ros_adapters, test_ros_action_service, test_ros_bridge
├── easy_sm_examples/               # Nav2 patrol/charging/estop example package
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── include/easy_sm_examples/
│   ├── launch/                     # patrol_demo.launch.py
│   ├── src/                        # patrol_self_check, patrol_demo_node, nav2_stub_server_node
│   └── test/
└── tests_e2e/                      # End-to-end audit & regression suite (with COLCON_IGNORE)
```

---

## Documentation Index

> Detailed design documents in `docs/` are currently written in Chinese.

| Document | Description |
|---|---|
| [Architecture Design](docs/architecture.md) | 4-package layered boundaries, HSM/LCA transitions & history semantics, RTC locking model, bounded priority queue & two-phase preemption protocol |
| [Core API Reference](docs/core_api.md) | Complete C++14 types, method signatures & thread-safety contracts across all 15 `<easy_sm/core/*.hpp>` headers |
| [Python tutorial](docs/python_tutorial.md) | Seven runnable examples covering events, patrol recovery, background actions and replay |
| [Python API](docs/python_api.md) | pip installation, transition syntax, callback context, nested states and history |
| [ROS 2 Interfaces & Integration](docs/ros2_interface.md) | All 9 `easy_sm_msgs` `.msg`/`.srv`/`.action` IDLs, `RosNodeInterfaces`, `RosActionState`/`RosServiceState`, `RosStateMachineBridge` & `sm_node` |
| [Extension & Practical Guide](docs/extension_guide.md) | Task authoring patterns, scoped blackboard usage, async epoch isolation, Nav2 example walkthrough, extension points & `AGENT.md` rules |

---

## Build & Test

### 1. Use `easy_sm_core` in a C++ application

You need CMake 3.16 or newer, a C++14 compiler and system threads. The library works without ROS, colcon or GTest. Build the [standalone example](easy_sm_core/examples/standalone/main.cpp) from the repository root.

```sh
cmake -S easy_sm_core/examples/standalone -B build/demo -DCMAKE_BUILD_TYPE=Release
cmake --build build/demo --config Release
```

Run `./build/demo/easy_sm_demo` or, with the Visual Studio generator, `.\build\demo\Release\easy_sm_demo.exe`. Expect `idle -> running`. The example calls `postEvent()` to enqueue the event and `processEvents()` to dispatch it. Call `tick()` periodically in your main loop for updates, timeouts or asynchronous cleanup.

**Build from source** by placing the core in `third_party/easy_sm_core` and adding these lines to your application's `CMakeLists.txt`.

```cmake
add_subdirectory(third_party/easy_sm_core EXCLUDE_FROM_ALL)
add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE easy_sm_core::easy_sm_core)
```

**Use an installed package** by replacing `add_subdirectory(...)` with `find_package(easy_sm_core CONFIG REQUIRED)`. Build and install from the repository root, then point `CMAKE_PREFIX_PATH` at the install prefix when configuring your application.

```sh
cmake -S easy_sm_core -B build/core -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --config Release
cmake --install build/core --config Release --prefix "$PWD/install/easy_sm_core"
```

Include `<easy_sm/core/builder.hpp>` in `main.cpp`. Both methods propagate the include path, minimum C++ standard and thread dependency. See the [example CMake project](easy_sm_core/examples/standalone/CMakeLists.txt) and [integration guide](docs/core_api.md#普通-c-项目接入) for package configuration and manual linking.

**Run the core unit tests** with GTest installed. The following commands work in Bash and PowerShell.

```sh
cmake -S easy_sm_core -B build/core-tests -DBUILD_TESTING=ON
cmake --build build/core-tests --config Release
cd build/core-tests
ctest -C Release --output-on-failure
cd ../..
```

### 2. Full ROS 2 Jazzy Build & Test

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_CXX_FLAGS="-Wall -Wextra -Wpedantic -Werror"
source install/setup.bash
ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST colcon test
colcon test-result --all --verbose
```

---

## Quick Start Examples (`easy_sm_examples` & `sm_node`)

After `colcon build` and `source install/setup.bash`, you can run:

1. **Non-interactive end-to-end self-check** (built-in local Nav2 stub verifying feedback, `Deep` history restoration, abort recovery, missing-server handling, and `Critical` emergency stop):

```bash
ros2 run easy_sm_examples patrol_self_check
```

2. **Launch the standalone Nav2 stub server and patrol demo node together**:

```bash
ros2 launch easy_sm_examples patrol_demo.launch.py
```

3. **Run the stub server and patrol node in separate terminals**:

```bash
# Terminal 1: Start local Nav2 NavigateToPose stub server
ros2 run easy_sm_examples nav2_stub_server_node

# Terminal 2: Start patrol demo node targeting the external action server
ros2 run easy_sm_examples patrol_demo_node --ros-args -p use_nav2_stub:=false
```

4. **Run the generic out-of-the-box demo state machine node `sm_node`**:

```bash
ros2 run easy_sm_ros sm_node
```

Observe and interactively control the state machine via ROS 2 CLI:

```bash
ros2 topic echo /patrol_demo_node/status
ros2 topic echo /patrol_demo_node/transitions
ros2 service call /patrol_demo_node/list_states easy_sm_msgs/srv/ListStates "{graph_format: 'mermaid'}"
ros2 service call /patrol_demo_node/switch_task easy_sm_msgs/srv/SwitchTask "{target_state: 'charging', preempt_policy: 1, params: [], reason: 'low_battery'}"
```
