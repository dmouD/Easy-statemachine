# Project: Easy-statemachine

## Architecture
Easy-statemachine is a production-grade, layered C++ hierarchical state machine (HSM) library for multi-task switching in robotics and ROS 2.

```
easy_sm_examples (C++17, ROS 2 Jazzy + nav2_msgs)
       │
       ▼
easy_sm_ros (C++14-style API, compiled as C++17 on Jazzy via rclcpp)
   ├──► easy_sm_msgs (Pure ROS 2 IDL: .msg/.srv/.action, zero C++)
   └──► easy_sm_core (Pure C++14, cxx_std_14, zero ROS dependencies)
```

### Package & Module Boundaries
1. **`easy_sm_core`**: Zero-ROS pure C++14 static/shared library (`build_type: cmake`, `cxx_std_14`). Houses HSM engine (`StateNode` flat hash map + `ActiveFrame` stack), LCP LCA transitions (`External`/`Internal`/`Local`), `Shallow`/`Deep` history, bounded priority event queue `(priority, -seq)` with `Critical` eviction, RTC `tick()`/`processEvents()`, two-phase cooperative preemption (`PendingPreempt`, `CancelToken`, `ExecutionEpoch` double-verification), scoped `Blackboard` with subscriptions, `StateMachineBuilder`, `TaskRegistry`/`IStateFactory`/`IConfigLoader`, hooks (`IStateMachineObserver`, `ITransitionInterceptor`), `IClock`/`ILogger`, and `IGraphExporter` (`MermaidExporter`, `DotExporter`).
2. **`easy_sm_msgs`**: Pure ROS 2 IDL package (`ament_cmake` + `rosidl_default_generators`, depends on `builtin_interfaces`, `action_msgs`). Zero C++ implementation code.
3. **`easy_sm_ros`**: Compositional ROS 2 adapter package (`ament_cmake`). Keeps C++14-compatible header/API style without passing any C++17 STL types (`std::any`, `std::optional`, `std::string_view`) to `easy_sm_core`, compiling as C++17 when linking Jazzy `rclcpp`. Uses `rclcpp::node_interfaces::Node*Interface::SharedPtr` so `RosStateMachineBridge` and `RosStateBase` work identically with `rclcpp::Node` and `rclcpp_lifecycle::LifecycleNode`.
4. **`easy_sm_examples`**: Demonstrates patrol / charging / emergency-stop preemption with `HistoryMode::Deep` HSM and `RosActionState<nav2_msgs::action::NavigateToPose>` (`#include "nav2_msgs/action/navigate_to_pose.hpp"`), plus a standalone runnable demo/self-check with local stub Nav2 server.
5. **Documentation (`README.md`, `docs/`)**: Root `README.md` and `docs/{architecture.md, core_api.md, ros2_interface.md, extension_guide.md}` (do NOT create/maintain `docs/接口文档.md`).

### Coding Standard (`AGENT.md` + `ORIGINAL_REQUEST.md`)
- Classes, structs, and enums: `UpperCamelCase` (`PascalCase`).
- Variables and member fields: `snake_case`.
- Methods/functions: `lowerCamelCase` matching `implementation_plan.md` & `ORIGINAL_REQUEST.md`.
- Comments: Every function and variable MUST have a clear Chinese comment explaining its purpose, with NO trailing period (`。` or `.`).
- `easy_sm_core`: Strict `cxx_std_14` (`g++ -std=c++14` clean). No `std::any`, `std::optional`, `std::string_view`, `[[nodiscard]]`, `namespace a::b`, CTAD, or `std::shared_mutex`.

## Feature Inventory
| # | Feature | Description | Milestone | Source |
|---|---------|-------------|-----------|--------|
| F1 | Pure C++14 Core Build & ROS Independence | `easy_sm_core` CMake (`cxx_std_14`, `build_type: cmake`), zero ROS deps, `g++ -std=c++14` clean | M1 | ORIGINAL_REQUEST R2, Acceptance; Survey 1, 3 |
| F2 | Core Types, Constants, `IClock` & `ILogger` | `types.hpp` enums/aliases/builtin events; `IClock`/`SteadyClock`/`MockClock`; `ILogger`/`NullLogger`/`ConsoleLogger` | M1 | implementation_plan §3.1; Survey 1 |
| F3 | `CancelToken` & `ExecutionEpoch` Isolation | `CancelToken`/`CancelSource` (`SharedState`), `ExecutionEpoch` monotonic `uint64_t` double-checked in `postEventIfCurrent` | M1 | ORIGINAL_REQUEST R2; implementation_plan §3.2 |
| F4 | Scoped `Blackboard` & Subscriptions | C++14 type-safe `HolderBase` + `type_index`, parent scope chain, `setGlobal`, `subscribe`/`unsubscribe`, `registerSerializer`/`dumpSummary` | M1 | ORIGINAL_REQUEST R2; implementation_plan §3.3 |
| F5 | States, Context, Events & Transitions | `Event`, `StateContext`, `IState`, `StateBase`, `CompositeState`, `LambdaState`, `TransitionRule`, `StateConfig`, `Hooks`, `TaskRegistry`, `Visualizer` | M1 | implementation_plan §3.4-3.7 |
| F6 | HSM Engine, Bubbling, History & LCP LCA | Flat `StateNode` map, `ActiveFrame` stack, reverse bubbling, `None`/`Shallow`/`Deep` history, LCP `lca_idx` (`-1` on `External` self-transition), `External`/`Internal`/`Local` | M2 | ORIGINAL_REQUEST R2; implementation_plan §2.2 |
| F7 | Bounded Priority Queue, RTC & `switchTask` Receipt | `(priority, -seq)` bounded queue, `QueueFull`, `Critical` eviction, RTC `tick()`/`processEvents()`, `WakeupCallback`, `UpdateResult`, timeout, optional `std::promise`/`std::future` receipt for `switchTask` | M2 | ORIGINAL_REQUEST R2; implementation_plan §2.3, §3.9 |
| F8 | Two-Phase Cooperative Preemption | `isPreemptable`, `PreemptPolicy` (`RejectIfBusy`/`Graceful`/`ForceImmediate`), `PendingPreempt`, `onPreemptRequested`/`onPreemptUpdate`, `preempt_timeout`, `Critical`/e-stop override | M2 | ORIGINAL_REQUEST R2; implementation_plan §2.4 |
| F9 | Builder, Hooks, Registry & Visualizers | `StateMachineBuilder` validation, `IStateMachineObserver`, `ITransitionInterceptor`, `IStateFactory`/`TaskRegistry`/`IConfigLoader`, `IGraphExporter`/`MermaidExporter`/`DotExporter` wiring | M2 | ORIGINAL_REQUEST R2; implementation_plan §3.8, §3.10-3.11 |
| F10 | `easy_sm_core` C++14 GTest Suite | Unit tests covering F2-F9 under strict `cxx_std_14` | M2 | ORIGINAL_REQUEST R4; Survey 1 |
| F11 | `easy_sm_msgs` Pure IDL Interfaces | 4 `.msg` (`KeyValue`, `StateInfo`, `TransitionEvent`, `StateMachineStatus`), 4 `.srv` (`PostEvent`, `SwitchTask`, `GetStatus`, `ListStates`), 1 `.action` (`ExecuteTask`), zero C++ | M3 | ORIGINAL_REQUEST R3; implementation_plan §4.1; Survey 2 |
| F12 | `easy_sm_ros` Core ROS 2 Adapters | `RosClock` (`use_sim_time`), `RosLogger`, `RosStateBase` (`Node*Interface` bundle for `Node` and `LifecycleNode`) | M4 | ORIGINAL_REQUEST R3; implementation_plan §4.2; Survey 2 |
| F13 | `easy_sm_ros` Async Action & Service States | `RosActionState<ActionT>` (`async_cancel_goal`, `AsyncCleanup`, epoch guard) & `RosServiceState<SrvT>` (`remove_pending_request` on timeout, epoch guard) | M4 | ORIGINAL_REQUEST R3; implementation_plan §4.2; Survey 2 |
| F14 | `easy_sm_ros` Bridge & Standalone Node | `RosStateMachineBridge` (`Node` & `LifecycleNode` mapping, separate `CallbackGroup`s, `~/status`, `~/transitions`, `~/post_event`, `~/switch_task`, `~/get_status`, `~/list_states`, `~/execute_task`), `sm_node` | M4 | ORIGINAL_REQUEST R3; implementation_plan §4.2; Survey 2 |
| F15 | `easy_sm_ros` Integration Tests | `ament_cmake_gtest` tests for Bridge topics/services/action, `LifecycleNode`, `RosClock` sim time, `RosActionState`/`RosServiceState` cancel & stale-epoch isolation | M4 | ORIGINAL_REQUEST R4; Survey 2 |
| F16 | `easy_sm_examples` Nav2 & HSM Demo | Patrol/charging/estop HSM (`HistoryMode::Deep`) + `RosActionState<nav2_msgs::action::NavigateToPose>` + local stub/self-check executable | M5 | ORIGINAL_REQUEST R4; implementation_plan §5; Survey 2, 3 |
| F17 | `README.md` & `docs/*.md` + Style Audit | Root `README.md` and `docs/{architecture,core_api,ros2_interface,extension_guide}.md` consistent 1:1 with code/IDL, valid links & Mermaid, full `AGENT.md` style compliance | M6 | ORIGINAL_REQUEST R1, Acceptance; Survey 1, 2 |
| F18 | Full E2E Verification & Tier 5 Hardening | Pass 100% E2E Tiers 1-4 (`TEST_READY.md`), complete Tier 5 adversarial coverage hardening, pass full `colcon build`, `colcon test`, `g++ -std=c++14` check | M7 | ORIGINAL_REQUEST Acceptance; Project Pattern |

## Milestones
| # | Name | Scope | Dependencies | Status |
|---|------|-------|--------------|--------|
| M1 | `easy_sm_core` Foundation Layer | CMake/package setup, `types`, `clock`, `logger`, `cancel_token`, `blackboard`, `event`, `state_context`, `state`, `lambda_state`, `transition`, `hooks`, `task_registry`, `visualizer` (F1-F5) | none | DONE (`easy_sm_core` Foundation 11/11 GTests, C++14 `-Werror`, ASan/UBSan/TSan, `dot -Tsvg` verified) |
| M2 | `easy_sm_core` Engine, Builder & GTests | `state_machine`, `builder`, full HSM/LCA/queue/preemption engine + C++14 GTest unit tests (F6-F10) | M1 | DONE (`easy_sm_core` 39/39 GTests, 128/128 E2E Core+IDL, C++14 `-Werror`, ASan/UBSan/TSan, C++17 ABI, `AGENT.md` verified) |
| M3 | `easy_sm_msgs` | Pure ROS 2 IDL interface package (F11) | none | DONE (`easy_sm_msgs` 9/9 IDL interfaces, 0 C++ files, `colcon build/test`, C++17 & Python bindings verified) |
| M4 | `easy_sm_ros` | Compositional ROS 2 adapter layer + integration tests (F12-F15) | M2, M3 | DONE (`easy_sm_ros` 26/26 GTests, `-Werror`, out-of-tree C++17 consumer, SimTime, `LifecycleNode`, `sm_node` CLI, `AGENT.md` verified) |
| M5 | `easy_sm_examples` | Patrol/Charge/E-Stop HSM + `nav2_msgs` NavigateToPose example & self-check (F16) | M2, M3, M4 | DONE (`easy_sm_examples` 6/6 tests, 11/11 E2E F16 pytests, `-Werror`, ASan+UBSan teardown torture, 20x `SIGINT`, `patrol_demo.launch.py`, `AGENT.md` verified) |
| M6 | Documentation & Style Sync | `README.md` + `docs/{architecture,core_api,ros2_interface,extension_guide}.md` + `AGENT.md` check (F17) | M2, M3, M4, M5 | DONE (5 docs verified 1:1 with code/IDLs, 0-byte `docs/接口文档.md`, 0 `AGENT.md` violations across 55 C++ files, 14/14 F17 E2E PASS, `36/36` colcon tests PASS) |
| M7 | Final Milestone (E2E & Hardening) | Phase 1: E2E Tiers 1-4 pass; Phase 2: Tier 5 adversarial coverage hardening + full acceptance suite (F18) | M2, M3, M4, M5, M6, E2E-Track | DONE (Phase 1 `207/207` / `199/199` PASS; Phase 2 Tier 5 Bugs 1-5 fixed & verified with `NO_REMAINING_GAPS`, `46/46` core + ASan/UBSan/TSan, `40/40` colcon `-Werror`, `207/207` E2E, `14/14` F17, 55/55 `AGENT.md` clean) |

### Parallel E2E Testing Track
| Track | Scope | Dependencies | Status |
|-------|-------|--------------|--------|
| E2E-Track | Requirement-driven opaque-box E2E test infra (`tests_e2e/` with `COLCON_IGNORE`) & Tiers 1-4 test cases covering F1-F17; publishes `TEST_READY.md` | none | DONE (`199/199` IDs / `207/207` JUnit PASS under `--clean --scope full --tier all`) |

## Code Layout
```text
/home/fishros/Easy-statemachine/
├── AGENT.md
├── PROJECT.md
├── README.md
├── docs/
│   ├── architecture.md
│   ├── core_api.md
│   ├── ros2_interface.md
│   └── extension_guide.md
├── easy_sm_core/
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── include/easy_sm/core/
│   │   ├── types.hpp, clock.hpp, logger.hpp, cancel_token.hpp, blackboard.hpp,
│   │   ├── event.hpp, state_context.hpp, state.hpp, lambda_state.hpp,
│   │   ├── transition.hpp, hooks.hpp, task_registry.hpp, visualizer.hpp,
│   │   └── state_machine.hpp, builder.hpp
│   ├── src/
│   └── test/
├── easy_sm_msgs/
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── msg/{KeyValue,StateInfo,TransitionEvent,StateMachineStatus}.msg
│   ├── srv/{PostEvent,SwitchTask,GetStatus,ListStates}.srv
│   └── action/ExecuteTask.action
├── easy_sm_ros/
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── include/easy_sm_ros/{ros_clock,ros_logger,ros_state_base,ros_action_state,ros_service_state,ros_bridge,sm_node}.hpp
│   ├── src/
│   └── test/
├── easy_sm_examples/
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── include/easy_sm_examples/
│   └── src/
└── tests_e2e/                 # E2E Testing Track (contains COLCON_IGNORE; run via TEST_READY.md)
```

## Interface Contracts

### `easy_sm_core` CMake Package Export (`M1` -> `M3`, `M4`)
- `easy_sm_core/package.xml` uses `<build_type>cmake</build_type>` and declares ONLY `<buildtool_depend>cmake</buildtool_depend>` and `<test_depend>gtest</test_depend>` (or no ROS packages whatsoever).
- `easy_sm_core/CMakeLists.txt` exports CMake package `easy_sm_core` with target `easy_sm_core::easy_sm_core` (`target_compile_features(easy_sm_core PUBLIC cxx_std_14)`), headers installed to `include/easy_sm/core/`.
- Core API namespace: `easy_sm::core`.
- `StateMachine::switchTask` provides both:
  - `ErrorCode switchTask(const StateId& target_state, PreemptPolicy policy = PreemptPolicy::Graceful, std::shared_ptr<Blackboard> task_params = nullptr, const std::string& reason = "");`
  - `std::future<ErrorCode> switchTaskAsync(const StateId& target_state, PreemptPolicy policy = PreemptPolicy::Graceful, std::shared_ptr<Blackboard> task_params = nullptr, const std::string& reason = "");` (internal `std::promise<ErrorCode>` settled when the switch completes or is rejected).
- `StateMachine::availableEvents() const` returns `std::vector<EventId>` of valid outgoing events from current active path + global rules (used by `StateMachineStatus.available_events` and `ListStates.srv`).
- `StateMachine::registeredStates() const` returns `std::vector<StateId>` (used by `ListStates.srv`).

### `easy_sm_msgs` IDL Contracts (`M2` -> `M3`, `M4`)
- `msg/KeyValue.msg`: `string key`, `string value`, `string type_hint`
- `msg/StateInfo.msg`: `string leaf_state`, `string[] active_path`, `float64 time_in_state_sec`, `bool is_preempting`
- `msg/TransitionEvent.msg`: `builtin_interfaces/Time stamp`, `string from_state`, `string to_state`, `string event_id`, `string reason`, `bool accepted`
- `msg/StateMachineStatus.msg`: `string name`, `bool running`, `StateInfo state`, `string[] available_events`
- `srv/PostEvent.srv`: `uint8 PRIORITY_LOW=0`, `uint8 PRIORITY_NORMAL=1`, `uint8 PRIORITY_HIGH=2`, `uint8 PRIORITY_CRITICAL=3`, `string event_id`, `uint8 priority`, `KeyValue[] params` --- `bool accepted`, `int32 error_code`, `string message`
- `srv/SwitchTask.srv`: `uint8 PREEMPT_REJECT_IF_BUSY=0`, `uint8 PREEMPT_GRACEFUL=1`, `uint8 PREEMPT_FORCE_IMMEDIATE=2`, `string target_state`, `uint8 preempt_policy`, `KeyValue[] params`, `string reason` --- `bool accepted`, `string previous_state`, `int32 error_code`, `string message`
- `srv/GetStatus.srv`: `bool include_blackboard` --- `StateMachineStatus status`, `KeyValue[] blackboard_summary`
- `srv/ListStates.srv`: `string graph_format` --- `string[] states`, `string graph_text`
- `action/ExecuteTask.action`: `string target_state`, `KeyValue[] params`, `float32 timeout_sec` --- `bool success`, `string final_state`, `int32 error_code`, `string message` --- `StateInfo current_state`, `float32 progress`

### `easy_sm_ros` <-> `easy_sm_core` & `easy_sm_examples` (`M3` -> `M4`)
- Namespace: `easy_sm::ros`.
- `RosNodeInterfaces`: struct holding `NodeBaseInterface`, `NodeClockInterface`, `NodeGraphInterface`, `NodeLoggingInterface`, `NodeParametersInterface`, `NodeServicesInterface`, `NodeTimersInterface`, `NodeTopicsInterface`, `NodeWaitablesInterface` (`SharedPtr`s), constructible from `rclcpp::Node::SharedPtr` or `rclcpp_lifecycle::LifecycleNode::SharedPtr`.
- `RosStateMachineBridge` mounts onto `rclcpp::Node::SharedPtr` or `rclcpp_lifecycle::LifecycleNode::SharedPtr`, exposes `~/status`, `~/transitions`, `~/post_event`, `~/switch_task`, `~/get_status`, `~/list_states`, `~/execute_task` on separate `CallbackGroup`s, and maps `LifecycleNode` `on_activate`->`start()`, `on_deactivate`->`stop()`, `on_cleanup`->`reset()`.
- `RosActionState<ActionT>` & `RosServiceState<SrvT>` use `ctx.epoch()` + `ctx.postEventIfCurrent(epoch, ...)` and cooperative cancellation (`async_cancel_goal` + `AsyncCleanup`, `remove_pending_request` on timeout).
- `easy_sm_examples` includes `nav2_msgs/action/navigate_to_pose.hpp` (snake_case for Jazzy).
