import os
import tempfile
from pathlib import Path

import pytest
from rclpy.serialization import deserialize_message, serialize_message

from conftest import WS_ROOT, run_cmd


MSGS_DIR = WS_ROOT / "easy_sm_msgs"


# ---------------------------------------------------------------------------
# Tier 1: F11 Pure IDL Interfaces
# ---------------------------------------------------------------------------


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F11_01_pure_idl_package_zero_cpp():
    """T1-F11-01: Verify easy_sm_msgs builds cleanly and contains zero C++ implementation files."""
    cpp_files = (
        list(MSGS_DIR.rglob("*.cpp"))
        + list(MSGS_DIR.rglob("*.cc"))
        + list(MSGS_DIR.rglob("*.hpp"))
        + list(MSGS_DIR.rglob("*.h"))
    )
    assert cpp_files == [], f"Found unexpected C++ files in easy_sm_msgs: {cpp_files}"

    pkg_xml = (MSGS_DIR / "package.xml").read_text(encoding="utf-8")
    assert "builtin_interfaces" in pkg_xml
    assert "action_msgs" in pkg_xml
    assert "rclcpp" not in pkg_xml

    res = run_cmd(["colcon", "build", "--packages-select", "easy_sm_msgs"], timeout=180)
    assert res.returncode == 0, res.stderr


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F11_02_ros2_interface_list_all_nine():
    """T1-F11-02: Verify ros2 interface list exposes the exact 9 easy_sm_msgs definitions."""
    res = run_cmd(["ros2", "interface", "list"])
    assert res.returncode == 0, res.stderr
    found = {line.strip() for line in res.stdout.splitlines() if "easy_sm_msgs/" in line}
    expected = {
        "easy_sm_msgs/msg/KeyValue",
        "easy_sm_msgs/msg/StateInfo",
        "easy_sm_msgs/msg/TransitionEvent",
        "easy_sm_msgs/msg/StateMachineStatus",
        "easy_sm_msgs/srv/PostEvent",
        "easy_sm_msgs/srv/SwitchTask",
        "easy_sm_msgs/srv/GetStatus",
        "easy_sm_msgs/srv/ListStates",
        "easy_sm_msgs/action/ExecuteTask",
    }
    assert found == expected


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F11_03_ros2_interface_show_four_msgs():
    """T1-F11-03: Verify ros2 interface show on all 4 .msg schemas matches PROJECT.md contracts."""
    checks = {
        "easy_sm_msgs/msg/KeyValue": ["string key", "string value", "string type_hint"],
        "easy_sm_msgs/msg/StateInfo": [
            "string leaf_state",
            "string[] active_path",
            "float64 time_in_state_sec",
            "bool is_preempting",
        ],
        "easy_sm_msgs/msg/TransitionEvent": [
            "builtin_interfaces/Time stamp",
            "string from_state",
            "string to_state",
            "string event_id",
            "string reason",
            "bool accepted",
        ],
        "easy_sm_msgs/msg/StateMachineStatus": [
            "string name",
            "bool running",
            "StateInfo state",
            "string[] available_events",
        ],
    }
    for iface, fields in checks.items():
        res = run_cmd(["ros2", "interface", "show", iface])
        assert res.returncode == 0, res.stderr
        for field in fields:
            assert field in res.stdout, f"Missing '{field}' in {iface}:\n{res.stdout}"


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F11_04_ros2_interface_show_four_srvs_and_constants():
    """T1-F11-04: Verify ros2 interface show on all 4 .srv schemas and enum constants."""
    checks = {
        "easy_sm_msgs/srv/PostEvent": [
            "uint8 PRIORITY_LOW=0",
            "uint8 PRIORITY_NORMAL=1",
            "uint8 PRIORITY_HIGH=2",
            "uint8 PRIORITY_CRITICAL=3",
            "string event_id",
            "uint8 priority",
            "KeyValue[] params",
            "bool accepted",
            "int32 error_code",
            "string message",
        ],
        "easy_sm_msgs/srv/SwitchTask": [
            "uint8 PREEMPT_REJECT_IF_BUSY=0",
            "uint8 PREEMPT_GRACEFUL=1",
            "uint8 PREEMPT_FORCE_IMMEDIATE=2",
            "string target_state",
            "uint8 preempt_policy",
            "KeyValue[] params",
            "string reason",
            "bool accepted",
            "string previous_state",
            "int32 error_code",
            "string message",
        ],
        "easy_sm_msgs/srv/GetStatus": [
            "bool include_blackboard",
            "StateMachineStatus status",
            "KeyValue[] blackboard_summary",
        ],
        "easy_sm_msgs/srv/ListStates": [
            "string graph_format",
            "string[] states",
            "string graph_text",
        ],
    }
    for iface, tokens in checks.items():
        res = run_cmd(["ros2", "interface", "show", iface])
        assert res.returncode == 0, res.stderr
        for tok in tokens:
            assert tok in res.stdout, f"Missing '{tok}' in {iface}:\n{res.stdout}"


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F11_05_execute_task_action_and_python_imports():
    """T1-F11-05: Verify ExecuteTask.action schema and Python IDL bindings import."""
    res = run_cmd(["ros2", "interface", "show", "easy_sm_msgs/action/ExecuteTask"])
    assert res.returncode == 0, res.stderr
    for tok in (
        "string target_state",
        "KeyValue[] params",
        "float32 timeout_sec",
        "bool success",
        "string final_state",
        "int32 error_code",
        "string message",
        "StateInfo current_state",
        "float32 progress",
    ):
        assert tok in res.stdout, f"Missing '{tok}' in ExecuteTask:\n{res.stdout}"

    from easy_sm_msgs.action import ExecuteTask
    from easy_sm_msgs.msg import KeyValue, StateInfo, StateMachineStatus, TransitionEvent
    from easy_sm_msgs.srv import GetStatus, ListStates, PostEvent, SwitchTask

    assert PostEvent.Request.PRIORITY_CRITICAL == 3
    assert SwitchTask.Request.PREEMPT_FORCE_IMMEDIATE == 2
    assert ExecuteTask.Goal() is not None
    assert KeyValue() is not None
    assert StateInfo() is not None
    assert StateMachineStatus() is not None
    assert TransitionEvent() is not None
    assert GetStatus.Request() is not None
    assert ListStates.Request() is not None


# ---------------------------------------------------------------------------
# Tier 2: F11 Boundary & CDR Serialization Cases
# ---------------------------------------------------------------------------


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F11_01_out_of_range_enum_cdr_transport():
    """T2-F11-01: Out-of-range uint8 enums survive CDR serialize/deserialize roundtrip."""
    from easy_sm_msgs.srv import PostEvent, SwitchTask

    post_req = PostEvent.Request(event_id="ev", priority=255)
    post_out = deserialize_message(serialize_message(post_req), PostEvent.Request)
    assert post_out.priority == 255

    sw_req = SwitchTask.Request(target_state="b", preempt_policy=99)
    sw_out = deserialize_message(serialize_message(sw_req), SwitchTask.Request)
    assert sw_out.preempt_policy == 99


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F11_02_default_messages_cdr_roundtrip():
    """T2-F11-02: Default-constructed messages survive CDR roundtrip."""
    from easy_sm_msgs.action import ExecuteTask
    from easy_sm_msgs.msg import KeyValue, StateInfo, StateMachineStatus, TransitionEvent

    for msg_cls in (KeyValue, StateInfo, TransitionEvent, StateMachineStatus, ExecuteTask.Goal):
        raw = serialize_message(msg_cls())
        decoded = deserialize_message(raw, msg_cls)
        assert decoded == msg_cls()


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F11_03_large_utf8_payload_cdr_roundtrip():
    """T2-F11-03: 100 KeyValue entries with Chinese UTF-8 & JSON payloads roundtrip losslessly."""
    from easy_sm_msgs.msg import KeyValue
    from easy_sm_msgs.srv import GetStatus

    resp = GetStatus.Response()
    resp.status.name = "巡检状态机"
    resp.blackboard_summary = [
        KeyValue(key=f"k_{i}", value=f'{{"task":"巡检任务","idx":{i}}}', type_hint="string")
        for i in range(100)
    ]
    decoded = deserialize_message(serialize_message(resp), GetStatus.Response)
    assert decoded.status.name == "巡检状态机"
    assert len(decoded.blackboard_summary) == 100
    assert decoded.blackboard_summary[99].value == '{"task":"巡检任务","idx":99}'


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F11_04_boundary_float_values_cdr_roundtrip():
    """T2-F11-04: Boundary float32/float64 values (0, -1, 1e9) roundtrip accurately."""
    from easy_sm_msgs.action import ExecuteTask
    from easy_sm_msgs.msg import StateInfo

    goal = ExecuteTask.Goal(target_state="s", timeout_sec=-1.0)
    goal_out = deserialize_message(serialize_message(goal), ExecuteTask.Goal)
    assert goal_out.timeout_sec == -1.0

    info = StateInfo(leaf_state="s", time_in_state_sec=1e9)
    info_out = deserialize_message(serialize_message(info), StateInfo)
    assert info_out.time_in_state_sec == 1e9


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F11_05_msg_only_downstream_ament_cmake_consumer():
    """T2-F11-05: Standalone ament_cmake consumer depending ONLY on easy_sm_msgs builds and runs."""
    with tempfile.TemporaryDirectory(prefix="e2e_f11_05_") as tmp:
        pkg_dir = Path(tmp) / "msg_only_consumer"
        pkg_dir.mkdir(parents=True)
        (pkg_dir / "package.xml").write_text(
            '<?xml version="1.0"?>\n'
            '<package format="3">\n'
            "  <name>msg_only_consumer</name>\n"
            "  <version>0.1.0</version>\n"
            "  <description>Msg only consumer</description>\n"
            '  <maintainer email="test@example.com">Test</maintainer>\n'
            "  <license>Apache-2.0</license>\n"
            "  <buildtool_depend>ament_cmake</buildtool_depend>\n"
            "  <depend>easy_sm_msgs</depend>\n"
            "  <export><build_type>ament_cmake</build_type></export>\n"
            "</package>\n",
            encoding="utf-8",
        )
        (pkg_dir / "CMakeLists.txt").write_text(
            "cmake_minimum_required(VERSION 3.16)\n"
            "project(msg_only_consumer LANGUAGES CXX)\n"
            "set(CMAKE_CXX_STANDARD 17)\n"
            "find_package(ament_cmake REQUIRED)\n"
            "find_package(easy_sm_msgs REQUIRED)\n"
            "add_executable(msg_probe main.cpp)\n"
            "ament_target_dependencies(msg_probe easy_sm_msgs)\n"
            "ament_package()\n",
            encoding="utf-8",
        )
        (pkg_dir / "main.cpp").write_text(
            '#include "easy_sm_msgs/msg/state_machine_status.hpp"\n'
            '#include "easy_sm_msgs/srv/post_event.hpp"\n'
            "int main() {\n"
            "  easy_sm_msgs::msg::StateMachineStatus st;\n"
            '  st.name = "msg_only";\n'
            "  return (easy_sm_msgs::srv::PostEvent::Request::PRIORITY_CRITICAL == 3 && !st.name.empty()) ? 0 : 1;\n"
            "}\n",
            encoding="utf-8",
        )
        bdir = Path(tmp) / "build"
        cfg = run_cmd(["cmake", "-S", str(pkg_dir), "-B", str(bdir)], cwd=tmp)
        assert cfg.returncode == 0, cfg.stderr
        bld = run_cmd(["cmake", "--build", str(bdir)], cwd=tmp)
        assert bld.returncode == 0, bld.stderr
        run = run_cmd([str(bdir / "msg_probe")], cwd=tmp)
        assert run.returncode == 0
