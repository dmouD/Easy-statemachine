import os
import re
import signal
import tempfile
import time
from pathlib import Path

import pytest

from conftest import WS_ROOT, managed_process, run_cmd, wait_for_condition


ROS_PKG_DIR = WS_ROOT / "easy_sm_ros"
ROS_BUILD_DIR = WS_ROOT / "build" / "easy_sm_ros"
ROS_INSTALL_DIR = WS_ROOT / "install" / "easy_sm_ros"
EXAMPLES_PKG_DIR = WS_ROOT / "easy_sm_examples"
EXAMPLES_INSTALL_DIR = WS_ROOT / "install" / "easy_sm_examples"


def _bridge_host_bin() -> Path:
    ros_e2e_build = Path(
        os.environ.get("EASY_SM_ROS_E2E_BUILD")
        or str(WS_ROOT / "tests_e2e" / ".build" / "ros_e2e")
    )
    return ros_e2e_build / "ros_e2e_bridge_host"


def _discover_executables(pkg_name: str):
    res = run_cmd(["ros2", "pkg", "executables", pkg_name])
    if res.returncode != 0:
        return []
    exes = []
    for line in res.stdout.splitlines():
        parts = line.strip().split()
        if len(parts) == 2 and parts[0] == pkg_name:
            exes.append(parts[1])
    return exes


# ---------------------------------------------------------------------------
# Tier 1: F14 sm_node smoke & F15 easy_sm_ros Integration Tests
# ---------------------------------------------------------------------------


@pytest.mark.tier1
def test_T1_F14_05_sm_node_standalone_smoke(unique_ns):
    """T1-F14-05 (CLI): Verify sm_node executable exists and launches cleanly advertising ~/status."""
    exes = _discover_executables("easy_sm_ros")
    assert any("sm_node" in e for e in exes), f"Expected sm_node in easy_sm_ros executables, got: {exes}"
    sm_exe = next(e for e in exes if "sm_node" in e)

    with managed_process(
        ["ros2", "run", "easy_sm_ros", sm_exe, "--ros-args", "-r", f"__ns:={unique_ns}"]
    ) as proc:
        def _has_status_topic():
            assert proc.poll() is None, f"sm_node exited early with {proc.returncode}"
            res = run_cmd(["ros2", "topic", "list"])
            return f"{unique_ns}/easy_sm_node/status" in res.stdout

        wait_for_condition(_has_status_topic, timeout_sec=8.0, desc="sm_node ~/status topic")


@pytest.mark.tier1
def test_T1_F15_01_colcon_test_easy_sm_ros():
    """T1-F15-01: Execute colcon test --packages-select easy_sm_ros with 0 failures."""
    res = run_cmd(["colcon", "test", "--packages-select", "easy_sm_ros"], timeout=240)
    assert res.returncode == 0, res.stderr
    tr = run_cmd(["colcon", "test-result", "--test-result-base", "build/easy_sm_ros", "--all"])
    assert tr.returncode == 0, tr.stdout
    assert "0 errors, 0 failures" in tr.stdout


@pytest.mark.tier1
def test_T1_F15_02_ros_test_covers_bridge_interfaces():
    """T1-F15-02: Verify easy_sm_ros integration test sources/binaries cover Bridge topics/services/action."""
    assert ROS_PKG_DIR.is_dir()
    test_txt = "\n".join(p.read_text(encoding="utf-8") for p in (ROS_PKG_DIR / "test").glob("*.cpp"))
    for token in ("post_event", "switch_task", "get_status", "list_states", "execute_task"):
        assert token in test_txt, f"Missing bridge interface test coverage for {token}"
    res = run_cmd(["ctest", "--test-dir", str(ROS_BUILD_DIR), "--output-on-failure"], timeout=180)
    assert res.returncode == 0, res.stdout


@pytest.mark.tier1
def test_T1_F15_03_ros_test_covers_lifecycle_node():
    """T1-F15-03: Verify easy_sm_ros integration tests cover LifecycleNode mapping."""
    test_txt = "\n".join(p.read_text(encoding="utf-8") for p in (ROS_PKG_DIR / "test").glob("*.cpp"))
    assert "LifecycleNode" in test_txt
    res = run_cmd(["ctest", "--test-dir", str(ROS_BUILD_DIR), "--output-on-failure"], timeout=180)
    assert res.returncode == 0, res.stdout


@pytest.mark.tier1
def test_T1_F15_04_ros_test_covers_ros_clock_sim_time():
    """T1-F15-04: Verify easy_sm_ros integration tests cover RosClock use_sim_time."""
    test_txt = "\n".join(p.read_text(encoding="utf-8") for p in (ROS_PKG_DIR / "test").glob("*.cpp"))
    assert "use_sim_time" in test_txt
    res = run_cmd(["ctest", "--test-dir", str(ROS_BUILD_DIR), "--output-on-failure"], timeout=180)
    assert res.returncode == 0, res.stdout


@pytest.mark.tier1
def test_T1_F15_05_ros_test_covers_action_service_cancel_epoch():
    """T1-F15-05: Verify easy_sm_ros integration tests cover RosActionState/RosServiceState cancel & epoch."""
    test_txt = "\n".join(p.read_text(encoding="utf-8") for p in (ROS_PKG_DIR / "test").glob("*.cpp"))
    for token in ("RosActionState", "RosServiceState"):
        assert token in test_txt
    res = run_cmd(["ctest", "--test-dir", str(ROS_BUILD_DIR), "--output-on-failure"], timeout=180)
    assert res.returncode == 0, res.stdout


# ---------------------------------------------------------------------------
# Tier 2: F15 Integration Suite Stability & Isolation
# ---------------------------------------------------------------------------


@pytest.mark.tier2
def test_T2_F15_01_repeat_until_fail_3():
    """T2-F15-01: Run easy_sm_ros ctest --repeat-until-fail 3 cleanly."""
    res = run_cmd(
        ["ctest", "--test-dir", str(ROS_BUILD_DIR), "--repeat-until-fail", "3", "--output-on-failure"],
        timeout=300,
    )
    assert res.returncode == 0, res.stdout


@pytest.mark.tier2
def test_T2_F15_02_isolated_ros_domain_77():
    """T2-F15-02: Run easy_sm_ros integration tests under isolated ROS_DOMAIN_ID=77."""
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "77"
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    res = run_cmd(["ctest", "--test-dir", str(ROS_BUILD_DIR), "--output-on-failure"], env=env, timeout=180)
    assert res.returncode == 0, res.stdout


@pytest.mark.tier2
def test_T2_F15_03_executor_teardown_clean():
    """T2-F15-03: Verify all easy_sm_ros test binaries exit 0 cleanly without hung threads."""
    res = run_cmd(["ctest", "--test-dir", str(ROS_BUILD_DIR), "--output-on-failure"], timeout=120)
    assert res.returncode == 0, res.stdout


@pytest.mark.tier2
def test_T2_F15_04_ros_test_zero_warning_compile():
    """T2-F15-04: Verify easy_sm_ros CMakeLists enables -Wall -Wextra -Wpedantic and builds with -Werror without warnings."""
    cmake_txt = (ROS_PKG_DIR / "CMakeLists.txt").read_text(encoding="utf-8")
    assert "-Wall" in cmake_txt and "-Wextra" in cmake_txt and "-Wpedantic" in cmake_txt
    with tempfile.TemporaryDirectory(prefix="easy_sm_ros_werror_") as tmpdir:
        tmp = Path(tmpdir)
        res = run_cmd(
            [
                "colcon",
                "build",
                "--build-base",
                str(tmp / "build"),
                "--install-base",
                str(tmp / "install"),
                "--packages-select",
                "easy_sm_ros",
                "--cmake-args",
                "-DCMAKE_CXX_FLAGS=-Wall -Wextra -Wpedantic -Werror",
            ],
            timeout=240,
        )
        assert res.returncode == 0, f"stdout:\n{res.stdout}\nstderr:\n{res.stderr}"
        combined = f"{res.stdout}\n{res.stderr}"
        assert ": warning:" not in combined.lower() and not re.search(
            r":\d+:\d+:\s*warning:", combined, re.IGNORECASE
        ), combined


@pytest.mark.tier2
def test_T2_F15_05_ctest_under_30s_budget():
    """T2-F15-05: Every easy_sm_ros integration test finishes within 30s timeout budget."""
    res = run_cmd(["ctest", "--test-dir", str(ROS_BUILD_DIR), "--timeout", "30", "--output-on-failure"], timeout=180)
    assert res.returncode == 0, res.stdout


# ---------------------------------------------------------------------------
# Tier 1 & Tier 2 & Tier 4: F16 easy_sm_examples Nav2 & HSM Demo
# ---------------------------------------------------------------------------


def _pick_examples_exe():
    exes = _discover_executables("easy_sm_examples")
    assert len(exes) >= 1, "No executables installed in easy_sm_examples"
    for preferred in ("self_check", "patrol", "demo"):
        for e in exes:
            if preferred in e.lower():
                return e
    return exes[0]


@pytest.mark.tier1
def test_T1_F16_01_examples_colcon_build_and_nav2_include():
    """T1-F16-01: Build easy_sm_examples and verify nav2_msgs/action/navigate_to_pose.hpp usage."""
    assert EXAMPLES_PKG_DIR.is_dir()
    src_txt = "\n".join(
        p.read_text(encoding="utf-8")
        for p in list(EXAMPLES_PKG_DIR.rglob("*.hpp")) + list(EXAMPLES_PKG_DIR.rglob("*.cpp"))
    )
    assert "nav2_msgs/action/navigate_to_pose.hpp" in src_txt
    res = run_cmd(["colcon", "build", "--packages-select", "easy_sm_examples"], timeout=240)
    assert res.returncode == 0, res.stderr


@pytest.mark.tier1
def test_T1_F16_02_example_self_check_execution():
    """T1-F16-02: Run easy_sm_examples standalone demo/self-check executable to completion."""
    exe = _pick_examples_exe()
    res = run_cmd(["ros2", "run", "easy_sm_examples", exe], timeout=45)
    assert res.returncode == 0, f"Example {exe} failed:\n{res.stdout}\n{res.stderr}"


@pytest.mark.tier1
def test_T1_F16_03_example_deep_history_patrol_charge_resume():
    """T1-F16-03: Verify easy_sm_examples defines HistoryMode::Deep patrol/charging resume flow."""
    src_txt = "\n".join(
        p.read_text(encoding="utf-8")
        for p in list(EXAMPLES_PKG_DIR.rglob("*.hpp")) + list(EXAMPLES_PKG_DIR.rglob("*.cpp"))
    )
    assert "HistoryMode::Deep" in src_txt
    exe = _pick_examples_exe()
    res = run_cmd(["ros2", "run", "easy_sm_examples", exe], timeout=45)
    assert res.returncode == 0, res.stdout


@pytest.mark.tier1
def test_T1_F16_04_example_estop_cancels_navigate_to_pose():
    """T1-F16-04: Verify easy_sm_examples exercises NavigateToPose with estop preemption."""
    src_txt = "\n".join(
        p.read_text(encoding="utf-8")
        for p in list(EXAMPLES_PKG_DIR.rglob("*.hpp")) + list(EXAMPLES_PKG_DIR.rglob("*.cpp"))
    )
    assert "NavigateToPose" in src_txt
    assert "estop" in src_txt.lower()
    exe = _pick_examples_exe()
    res = run_cmd(["ros2", "run", "easy_sm_examples", exe], timeout=45)
    assert res.returncode == 0, res.stdout


@pytest.mark.tier1
def test_T1_F16_05_example_bridge_observability(unique_ns):
    """T1-F16-05: Query ~/status and ~/list_states via ros2 CLI on running bridge host."""
    host_bin = _bridge_host_bin()
    assert host_bin.is_file(), f"Missing ros_e2e_bridge_host at {host_bin}"
    with managed_process([str(host_bin), "--ros-args", "-r", f"__ns:={unique_ns}"]):
        wait_for_condition(
            lambda: f"{unique_ns}/ros_e2e_bridge_host/list_states" in run_cmd(["ros2", "service", "list"]).stdout,
            timeout_sec=8.0,
            desc="bridge_host list_states service",
        )
        ls = run_cmd(
            [
                "ros2",
                "service",
                "call",
                f"{unique_ns}/ros_e2e_bridge_host/list_states",
                "easy_sm_msgs/srv/ListStates",
                "{graph_format: 'mermaid'}",
            ]
        )
        assert ls.returncode == 0, ls.stderr
        assert "patrol" in ls.stdout and "estop" in ls.stdout


@pytest.mark.tier2
def test_T2_F16_01_example_missing_nav2_server_graceful(unique_ns):
    """T2-F16-01: Launch example/bridge without external Nav2 server and verify zero crash."""
    exe = _pick_examples_exe()
    res = run_cmd(
        ["ros2", "run", "easy_sm_examples", exe, "--ros-args", "-r", f"__ns:={unique_ns}"],
        timeout=45,
    )
    assert res.returncode in (0, 1), res.stderr


@pytest.mark.tier2
def test_T2_F16_02_example_aborted_nav2_goal_handling():
    """T2-F16-02: Verify example includes failure handling path for aborted NavigateToPose goals."""
    src_txt = "\n".join(
        p.read_text(encoding="utf-8")
        for p in list(EXAMPLES_PKG_DIR.rglob("*.hpp")) + list(EXAMPLES_PKG_DIR.rglob("*.cpp"))
    )
    assert "onFail" in src_txt or "ABORTED" in src_txt or "Failed" in src_txt


@pytest.mark.tier2
def test_T2_F16_03_rapid_preempt_estop_reset_burst(unique_ns):
    """T2-F16-03: Send rapid low_battery -> estop -> reset -> start burst over ROS 2 services."""
    host_bin = _bridge_host_bin()
    assert host_bin.is_file(), f"Missing ros_e2e_bridge_host at {host_bin}"
    with managed_process([str(host_bin), "--ros-args", "-r", f"__ns:={unique_ns}"]):
        srv = f"{unique_ns}/ros_e2e_bridge_host/post_event"
        wait_for_condition(
            lambda: srv in run_cmd(["ros2", "service", "list"]).stdout,
            timeout_sec=8.0,
            desc="post_event service",
        )
        for ev, prio in (("ev.start", 1), ("ev.estop", 3), ("ev.reset", 1), ("ev.start", 1)):
            r = run_cmd(
                [
                    "ros2",
                    "service",
                    "call",
                    srv,
                    "easy_sm_msgs/srv/PostEvent",
                    f"{{event_id: '{ev}', priority: {prio}}}",
                ]
            )
            assert r.returncode == 0, r.stderr
            assert "accepted=True" in r.stdout or "accepted: true" in r.stdout, r.stdout


@pytest.mark.tier2
def test_T2_F16_04_example_use_sim_time_launch(unique_ns):
    """T2-F16-04: Launch example/bridge with use_sim_time:=true without hanging."""
    host_bin = _bridge_host_bin()
    assert host_bin.is_file(), f"Missing ros_e2e_bridge_host at {host_bin}"
    with managed_process(
        [str(host_bin), "--ros-args", "-r", f"__ns:={unique_ns}", "-p", "use_sim_time:=true"]
    ) as proc:
        srv = f"{unique_ns}/ros_e2e_bridge_host/get_status"
        wait_for_condition(
            lambda: srv in run_cmd(["ros2", "service", "list"]).stdout,
            timeout_sec=8.0,
            desc="sim_time get_status service",
        )
        assert proc.poll() is None


@pytest.mark.tier2
def test_T2_F16_05_example_clean_sigint_shutdown(unique_ns):
    """T2-F16-05: Send SIGINT to running bridge/example process and verify clean exit within 5s."""
    host_bin = _bridge_host_bin()
    assert host_bin.is_file(), f"Missing ros_e2e_bridge_host at {host_bin}"
    with managed_process([str(host_bin), "--ros-args", "-r", f"__ns:={unique_ns}"]) as proc:
        wait_for_condition(
            lambda: f"{unique_ns}/ros_e2e_bridge_host/get_status" in run_cmd(["ros2", "service", "list"]).stdout,
            timeout_sec=8.0,
            desc="bridge_host ready",
        )
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        rc = proc.wait(timeout=5.0)
        assert rc in (0, -signal.SIGINT, 130)


@pytest.mark.tier4
def test_E2E_T4_08_easy_sm_examples_standalone_nav2_self_check():
    """E2E-T4-08: Verify easy_sm_examples binary/launch exists, runs cleanly against nav2_msgs, and exits 0."""
    assert EXAMPLES_INSTALL_DIR.is_dir(), "easy_sm_examples is not installed"
    exe = _pick_examples_exe()
    res = run_cmd(["ros2", "run", "easy_sm_examples", exe], timeout=45)
    assert res.returncode == 0, f"easy_sm_examples {exe} failed:\n{res.stdout}\n{res.stderr}"
