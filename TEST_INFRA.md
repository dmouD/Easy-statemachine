# Easy-statemachine E2E Test Infrastructure (`TEST_INFRA.md`)

## 1. Purpose & Opaque-Box Testing Contract

This document defines the requirement-driven, opaque-box End-to-End (E2E) test infrastructure for **Easy-statemachine**, grounded strictly in:
- `docs/architecture.md`, `docs/core_api.md`, `docs/ros2_interface.md`, `docs/extension_guide.md` (`R1`–`R4`, Acceptance Criteria)
- `PROJECT.md` (§ Feature Inventory `F1`–`F17` / `N = 17`, § Code Layout, § Interface Contracts)
- `AGENT.md` (C++ naming and period-less Chinese comment standards)

### Opaque-Box Boundaries
1. **Public API & Schema Only**: Tests under `tests_e2e/` interact exclusively with installed CMake targets (`easy_sm_core::easy_sm_core`, `easy_sm_msgs`, `easy_sm_ros`), public headers (`<easy_sm/core/*.hpp>`, `<easy_sm_ros/*.hpp>`), ROS 2 `.msg`/`.srv`/`.action` definitions, built executables (`sm_node`, `easy_sm_examples`), `colcon`/`ctest`/`ros2` CLIs, and repository documentation (`README.md`, `docs/*.md`).
2. **Zero Internal Coupling**: E2E tests MUST NOT include private headers from `*/src/` or depend on unexported internal symbols.
3. **Workspace Isolation (`COLCON_IGNORE`)**: `tests_e2e/COLCON_IGNORE` ensures `colcon list`, `colcon build`, and `colcon test` in `/home/fishros/Easy-statemachine` never descend into `tests_e2e/`.

---

## 2. Repository Test Layout (`tests_e2e/`)

```text
tests_e2e/
├── COLCON_IGNORE                         # Isolates tests_e2e from workspace colcon build/test
├── README.md                             # Quick usage guide and runner overview
├── run_e2e.sh                            # Unified CLI runner (--tier, --scope, --no-build, --clean)
├── pytest.ini                            # Registers tier1..tier4 & core_idl markers, xunit2 JUnit output
├── conftest.py                           # Shared workspace paths, isolated subprocess & ROS helpers
├── core_e2e/                             # [Harness A] Standalone pure-C++14 CMake consumer (zero ROS)
│   ├── CMakeLists.txt                    # CXX_STANDARD 14, find_package(easy_sm_core REQUIRED)
│   ├── include/
│   │   └── core_e2e_fixtures.hpp         # Opaque-box observers, interceptors, registry & config loader
│   ├── src/
│   │   ├── test_tier1_foundation.cpp     # T1-F02..F05 (20 cases)
│   │   ├── test_tier1_engine.cpp         # T1-F06..F09 (20 cases)
│   │   ├── test_tier2_foundation.cpp     # T2-F02..F05 (20 cases)
│   │   ├── test_tier2_engine.cpp         # T2-F06..F09 (20 cases)
│   │   ├── test_tier3_core_pairwise.cpp  # E2E-T3-01..05, 07..10 (9 cases)
│   │   └── test_tier4_core_scenarios.cpp # E2E-T4-04, E2E-T4-05 (2 cases)
│   └── scripts/
│       └── test_f01_f10_build_checks.py  # T1/T2 F1 & F10 (20 cases) + E2E-T3-10 / E2E-T4-04 g++/ldd gates
├── ros_e2e/                              # [Harness B] ROS 2 C++17 & Python E2E harness
│   ├── CMakeLists.txt                    # Builds ros_e2e_f11_tests always; ros_e2e_tests if easy_sm_ros found
│   ├── cpp/
│   │   ├── include/
│   │   │   └── ros_e2e_stubs.hpp         # Stub Fibonacci, SetBool, Trigger, NavigateToPose & /clock
│   │   └── src/
│   │       ├── test_f11_idl_cpp.cpp      # C++17 easy_sm_msgs IDL serialization checks
│   │       ├── test_tier1_ros_adapters.cpp   # T1-F12..F14 (15 cases)
│   │       ├── test_tier2_ros_edges.cpp      # T2-F12-01..03,05, T2-F13..F14 (14 cases)
│   │       ├── test_tier3_ros_pairwise.cpp   # E2E-T3-06, 11..18 (9 cases)
│   │       ├── test_tier4_ros_scenarios.cpp  # E2E-T4-01, 02, 03, 06, 07 (5 cases)
│   │       └── bridge_host_node.cpp          # Helper executable hosting RosStateMachineBridge
│   └── pytest/
│       ├── test_f11_idl_py.py            # T1-F11-01..05, T2-F11-01..05 (10 cases)
│       └── test_f14_f15_f16_ros_cli.py   # T1-F14-05 (sm_node), F15 (10), F16 (10), E2E-T4-08 (1)
├── audit/                                # [Harness C] Docs, IDL consistency, AGENT.md & inventory gates
│   ├── verify_inventory.py               # Verifies 199 unique case IDs across TEST_INFRA.md & tests_e2e/
│   └── test_f17_docs_and_style.py        # T1/T2 F17 (10), T2-F12-04, E2E-T3-19, E2E-T3-20, E2E-T4-09
├── .build/                               # Ephemeral out-of-source CMake build artifacts
└── .results/                             # Ephemeral JUnit XMLs and summary.json
```

---

## 3. Environment Prerequisites & Isolation

1. **Host Prerequisites**: ROS 2 Jazzy (`/opt/ros/jazzy/setup.bash`), `cmake >= 3.16`, `g++` (supporting `-std=c++14` and `-std=c++17`), `python3`, `pytest`, `GTest`, `colcon`, and Graphviz `dot` (optional graceful check for `dot -Tsvg` if unavailable).
2. **ROS-Free Core Isolation**: `tests_e2e/core_e2e/` is configured and built inside a subshell that explicitly unsets `AMENT_PREFIX_PATH`, `COLCON_PREFIX_PATH`, `ROS_DISTRO`, and `ROS_VERSION`, setting `CMAKE_PREFIX_PATH="${WS_ROOT}/install/easy_sm_core"`.
3. **ROS 2 DDS Domain Isolation**: `run_e2e.sh` sources `/opt/ros/jazzy/setup.bash` and `${WS_ROOT}/install/setup.bash`, and exports `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and `ROS_DOMAIN_ID="${E2E_ROS_DOMAIN_ID:-97}"`.
4. **Process Cleanup**: All spawned subprocesses in Python tests are managed via `managed_process()` with process-group termination (`SIGTERM` followed by `SIGKILL` fallback) so zero orphan nodes survive test exit.

---

## 4. Test Runner CLI (`tests_e2e/run_e2e.sh`)

### Supported Options
- `--tier <1|2|3|4|all>`: Select tier(s) to execute (default: `all`). Invalid values exit `2`.
- `--scope <full|core-idl>`:
  - `full` (default): Executes all 17 features (`F1`–`F17`) across selected tiers; **fails immediately with exit code `1`** if `easy_sm_ros` or `easy_sm_examples` are missing or not built.
  - `core-idl`: Executes pure-core and IDL features (`F1`–`F11` plus core Tier 3/4 cases) against `install/easy_sm_core` and `install/easy_sm_msgs` before M4/M5 packages exist.
- `--no-build`: Skip CMake configure/build of `core_e2e` and `ros_e2e`.
- `--clean`: Remove `tests_e2e/.build` and `tests_e2e/.results` before building and running.
- `--report-json <path>`: Write machine-readable JSON run summary (also written to `tests_e2e/.results/summary.json`).
- `--help` / `-h`: Print CLI usage and exit `0`.

### Execution Sequence & Exit Contract
1. Validate arguments and workspace setup.
2. Unless `--no-build`, build `tests_e2e/core_e2e` in a ROS-stripped environment, then build `tests_e2e/ros_e2e` in a ROS-sourced environment.
3. For `--scope full`, assert `easy_sm_ros` and `easy_sm_examples` are installed and `ros_e2e_tests` was built.
4. For each selected tier `T`, run `core_e2e_tests --gtest_filter="Tier${T}_*"`, `ros_e2e_f11_tests` (Tiers 1–2), `ros_e2e_tests --gtest_filter="Tier${T}_*"` (`full` scope), and `pytest` filtered by `-m "tier${T}"` (or `-m "tier${T} and core_idl"` in `core-idl` scope).
5. Emit JUnit XML files under `tests_e2e/.results/`, print a summary table, and exit `0` **if and only if** every executed build and test step exits `0`.

---

## 5. Opaque-Box Harnesses & Fixtures

### 5.1 Core C++14 Harness (`tests_e2e/core_e2e/`)
- Compiled strictly with `CMAKE_CXX_STANDARD 14`, `CMAKE_CXX_EXTENSIONS OFF`, `-Wall -Wextra -Wpedantic`.
- Links only `easy_sm_core::easy_sm_core` and `GTest::gtest_main`.
- Fixtures in `core_e2e_fixtures.hpp`: `RecordingObserver`, `GuardedInterceptor`, `CountingState`, `AsyncPreemptState`, `ParamState`, `StaticConfigLoader`, `CapturingLogger`.
- GTest naming convention: `Tier<1|2>_F<02..09>_*`, `Tier3_E2E_T3_*`, `Tier4_E2E_T4_*`.

### 5.2 ROS 2 C++ Harness (`tests_e2e/ros_e2e/cpp/`)
- Compiled as C++17 (`rclcpp` Jazzy requirement).
- `ros_e2e_f11_tests`: Always built against `easy_sm_msgs` to verify C++17 consumer compilation and CDR serialization boundaries.
- `ros_e2e_tests` & `ros_e2e_bridge_host`: Built automatically when `find_package(easy_sm_ros QUIET)` succeeds.
- Stub servers in `ros_e2e_stubs.hpp`: controllable `Fibonacci` action server, `NavigateToPose` action server (supporting feedback, stall-after-cancel, and abort), `SetBool`/`Trigger` service servers (supporting delayed response), and `/clock` publisher.

### 5.3 ROS 2 Python, CLI, Build & Docs Harness (`tests_e2e/core_e2e/scripts/`, `tests_e2e/ros_e2e/pytest/`, `tests_e2e/audit/`)
- Driven by `pytest` with markers `@pytest.mark.tier1`, `@pytest.mark.tier2`, `@pytest.mark.tier3`, `@pytest.mark.tier4`, and `@pytest.mark.core_idl`.
- Covers out-of-tree `colcon` / `g++ -std=c++14` / sanitizer checks (`F1`, `F10`), `ros2 interface` & Python IDL checks (`F11`), `sm_node` / `colcon test` / `easy_sm_examples` CLI checks (`F14`–`F16`), and docs/link/Mermaid/`AGENT.md` compliance (`F17`).

---

## 6. 4-Tier Coverage Methodology & F1–F17 Traceability Matrix

Coverage thresholds for `N = 17` deliverable features (`F1`–`F17`):
- **Tier 1 (Feature Coverage)**: `5` cases/feature × `17` = **85 cases** (`T1-F01-01` .. `T1-F17-05`).
- **Tier 2 (Boundary & Corner Cases)**: `5` cases/feature × `17` = **85 cases** (`T2-F01-01` .. `T2-F17-05`).
- **Tier 3 (Cross-Feature Pairwise)**: **20 cases** (`E2E-T3-01` .. `E2E-T3-20`, threshold `>= 17`).
- **Tier 4 (Real-World Scenarios)**: **9 scenarios** (`E2E-T4-01` .. `E2E-T4-09`, threshold `>= max(5, ceil(17/2)) = 9`).
- **Total E2E Cases**: **199**.

### Feature Coverage & Case ID Inventory (`F1`–`F17`)

| Feature | Tier 1 Cases (5 each) | Tier 2 Cases (5 each) | Tier 3 Pairwise | Tier 4 Scenarios |
|---|---|---|---|---|
| **F1** Pure C++14 Core Build & ROS Independence | `T1-F01-01`, `T1-F01-02`, `T1-F01-03`, `T1-F01-04`, `T1-F01-05` | `T2-F01-01`, `T2-F01-02`, `T2-F01-03`, `T2-F01-04`, `T2-F01-05` | `E2E-T3-10`, `E2E-T3-20` | `E2E-T4-04`, `E2E-T4-09` |
| **F2** Core Types, `IClock` & `ILogger` | `T1-F02-01`, `T1-F02-02`, `T1-F02-03`, `T1-F02-04`, `T1-F02-05` | `T2-F02-01`, `T2-F02-02`, `T2-F02-03`, `T2-F02-04`, `T2-F02-05` | `E2E-T3-05`, `E2E-T3-10` | `E2E-T4-04`, `E2E-T4-06` |
| **F3** `CancelToken` & `ExecutionEpoch` | `T1-F03-01`, `T1-F03-02`, `T1-F03-03`, `T1-F03-04`, `T1-F03-05` | `T2-F03-01`, `T2-F03-02`, `T2-F03-03`, `T2-F03-04`, `T2-F03-05` | `E2E-T3-04`, `E2E-T3-06` | `E2E-T4-02`, `E2E-T4-04` |
| **F4** Scoped `Blackboard` & Subscriptions | `T1-F04-01`, `T1-F04-02`, `T1-F04-03`, `T1-F04-04`, `T1-F04-05` | `T2-F04-01`, `T2-F04-02`, `T2-F04-03`, `T2-F04-04`, `T2-F04-05` | `E2E-T3-01`, `E2E-T3-08`, `E2E-T3-10` | `E2E-T4-01`, `E2E-T4-04`, `E2E-T4-05`, `E2E-T4-07` |
| **F5** States, Context, Events & Transitions | `T1-F05-01`, `T1-F05-02`, `T1-F05-03`, `T1-F05-04`, `T1-F05-05` | `T2-F05-01`, `T2-F05-02`, `T2-F05-03`, `T2-F05-04`, `T2-F05-05` | `E2E-T3-07`, `E2E-T3-09` | `E2E-T4-01`, `E2E-T4-04` |
| **F6** HSM Engine, Bubbling, History & LCP LCA | `T1-F06-01`, `T1-F06-02`, `T1-F06-03`, `T1-F06-04`, `T1-F06-05` | `T2-F06-01`, `T2-F06-02`, `T2-F06-03`, `T2-F06-04`, `T2-F06-05` | `E2E-T3-01`, `E2E-T3-02`, `E2E-T3-05` | `E2E-T4-01`, `E2E-T4-04`, `E2E-T4-05` |
| **F7** Bounded Priority Queue, RTC & `switchTask` | `T1-F07-01`, `T1-F07-02`, `T1-F07-03`, `T1-F07-04`, `T1-F07-05` | `T2-F07-01`, `T2-F07-02`, `T2-F07-03`, `T2-F07-04`, `T2-F07-05` | `E2E-T3-02`, `E2E-T3-03`, `E2E-T3-05`, `E2E-T3-09` | `E2E-T4-02`, `E2E-T4-03`, `E2E-T4-06`, `E2E-T4-07` |
| **F8** Two-Phase Cooperative Preemption | `T1-F08-01`, `T1-F08-02`, `T1-F08-03`, `T1-F08-04`, `T1-F08-05` | `T2-F08-01`, `T2-F08-02`, `T2-F08-03`, `T2-F08-04`, `T2-F08-05` | `E2E-T3-03`, `E2E-T3-04`, `E2E-T3-15` | `E2E-T4-01`, `E2E-T4-02`, `E2E-T4-06`, `E2E-T4-07` |
| **F9** Builder, Hooks, Registry & Visualizers | `T1-F09-01`, `T1-F09-02`, `T1-F09-03`, `T1-F09-04`, `T1-F09-05` | `T2-F09-01`, `T2-F09-02`, `T2-F09-03`, `T2-F09-04`, `T2-F09-05` | `E2E-T3-07`, `E2E-T3-08`, `E2E-T3-09`, `E2E-T3-10`, `E2E-T3-14` | `E2E-T4-05`, `E2E-T4-09` |
| **F10** `easy_sm_core` C++14 GTest Suite | `T1-F10-01`, `T1-F10-02`, `T1-F10-03`, `T1-F10-04`, `T1-F10-05` | `T2-F10-01`, `T2-F10-02`, `T2-F10-03`, `T2-F10-04`, `T2-F10-05` | `E2E-T3-20` | `E2E-T4-09` |
| **F11** `easy_sm_msgs` Pure IDL Interfaces | `T1-F11-01`, `T1-F11-02`, `T1-F11-03`, `T1-F11-04`, `T1-F11-05` | `T2-F11-01`, `T2-F11-02`, `T2-F11-03`, `T2-F11-04`, `T2-F11-05` | `E2E-T3-11`, `E2E-T3-12`, `E2E-T3-17`, `E2E-T3-19` | `E2E-T4-01`, `E2E-T4-03`, `E2E-T4-07`, `E2E-T4-09` |
| **F12** `easy_sm_ros` Core ROS 2 Adapters | `T1-F12-01`, `T1-F12-02`, `T1-F12-03`, `T1-F12-04`, `T1-F12-05` | `T2-F12-01`, `T2-F12-02`, `T2-F12-03`, `T2-F12-04`, `T2-F12-05` | `E2E-T3-13`, `E2E-T3-16`, `E2E-T3-18` | `E2E-T4-01`, `E2E-T4-06` |
| **F13** `easy_sm_ros` Async Action & Service States | `T1-F13-01`, `T1-F13-02`, `T1-F13-03`, `T1-F13-04`, `T1-F13-05` | `T2-F13-01`, `T2-F13-02`, `T2-F13-03`, `T2-F13-04`, `T2-F13-05` | `E2E-T3-06`, `E2E-T3-16`, `E2E-T3-18` | `E2E-T4-01`, `E2E-T4-02` |
| **F14** `easy_sm_ros` Bridge & Standalone Node | `T1-F14-01`, `T1-F14-02`, `T1-F14-03`, `T1-F14-04`, `T1-F14-05` | `T2-F14-01`, `T2-F14-02`, `T2-F14-03`, `T2-F14-04`, `T2-F14-05` | `E2E-T3-11`, `E2E-T3-12`, `E2E-T3-14`, `E2E-T3-15`, `E2E-T3-17`, `E2E-T3-18` | `E2E-T4-01`, `E2E-T4-02`, `E2E-T4-03`, `E2E-T4-06`, `E2E-T4-07` |
| **F15** `easy_sm_ros` Integration Tests | `T1-F15-01`, `T1-F15-02`, `T1-F15-03`, `T1-F15-04`, `T1-F15-05` | `T2-F15-01`, `T2-F15-02`, `T2-F15-03`, `T2-F15-04`, `T2-F15-05` | `E2E-T3-20` | `E2E-T4-09` |
| **F16** `easy_sm_examples` Nav2 & HSM Demo | `T1-F16-01`, `T1-F16-02`, `T1-F16-03`, `T1-F16-04`, `T1-F16-05` | `T2-F16-01`, `T2-F16-02`, `T2-F16-03`, `T2-F16-04`, `T2-F16-05` | *(covered via T4-01/T4-02/T4-08)* | `E2E-T4-01`, `E2E-T4-02`, `E2E-T4-08`, `E2E-T4-09` |
| **F17** `README.md` & `docs/*.md` + Style Audit | `T1-F17-01`, `T1-F17-02`, `T1-F17-03`, `T1-F17-04`, `T1-F17-05` | `T2-F17-01`, `T2-F17-02`, `T2-F17-03`, `T2-F17-04`, `T2-F17-05` | `E2E-T3-19`, `E2E-T3-20` | `E2E-T4-09` |

### Real-World Tier 4 Scenarios (9 Scenarios)
1. `E2E-T4-01`: Autonomous Mobile Robot Patrol -> Nav2 `NavigateToPose` Waypoint Navigation -> Low-Battery Charging -> `HistoryMode::Deep` Resume.
2. `E2E-T4-02`: Mid-Navigation Emergency Stop (`Critical` / `"*"`) Preempting Nav2 Action + `ExecutionEpoch` Isolation of Delayed Nav2 Result.
3. `E2E-T4-03`: Managed `LifecycleNode` Robot Supervisor Controlled End-to-End via ROS 2 Services, Topics & Action.
4. `E2E-T4-04`: Standalone Pure C++14 Embedded Mission Controller Compiled with `g++ -std=c++14` (Zero ROS Linkage).
5. `E2E-T4-05`: Dynamic `TaskRegistry` + `IConfigLoader` Mission Loading + DOT/Mermaid Topology Audit.
6. `E2E-T4-06`: `use_sim_time` Gazebo-Style `/clock`-Driven Mission Timeouts & Preemption Deadlines.
7. `E2E-T4-07`: High-Concurrency Multi-Client HMI Stress (`PostEvent`, `SwitchTask`, `ExecuteTask` Cancel, `GetStatus`).
8. `E2E-T4-08`: `easy_sm_examples` Standalone Launch/Self-Check Verification Against `nav2_msgs`.
9. `E2E-T4-09`: Full Acceptance Audit (`colcon build`, `colcon test`, `g++ -std=c++14`, `AGENT.md` Style, Docs & `docs/接口文档.md` Guard).

---

## 7. Determinism, Troubleshooting & Maintenance

1. **Deterministic Time**: Core timeout and preemption tests use `easy_sm::core::MockClock` (`T1-F02-03`, `T1-F07-04`, `T2-F07-03`, `T2-F08-01`, `E2E-T3-04`, `E2E-T3-05`, `E2E-T4-04`); ROS sim-time tests use `use_sim_time:=true` with deterministic `/clock` publications (`T1-F12-04`, `E2E-T3-13`, `E2E-T4-06`).
2. **Condition Polling**: Asynchronous ROS 2 tests poll predicates with bounded timeouts (`wait_for_condition`) rather than relying on fragile fixed `sleep()` durations.
3. **Diagnostic Commands**:
   - Workspace isolation: `colcon list --base-paths /home/fishros/Easy-statemachine` (must list only 4 workspace packages).
   - ROS independence: `ldd tests_e2e/.build/core_e2e/core_e2e_tests | grep -E 'rcl|ros|ament'` (must exit `1`).
   - DOT validation: `dot -Tsvg <graph.dot> -o /dev/null`.
   - Case inventory audit: `python3 tests_e2e/audit/verify_inventory.py`.
4. **Maintenance Rule**: Whenever `PROJECT.md § Interface Contracts` or `F1`–`F17` boundaries change, update `TEST_INFRA.md` and run `python3 tests_e2e/audit/verify_inventory.py` alongside `tests_e2e/run_e2e.sh`.
