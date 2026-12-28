import os
import re
import shutil
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from conftest import BUILD_DIR, WS_ROOT, ros_stripped_env, run_cmd


CORE_DIR = WS_ROOT / "easy_sm_core"
CORE_INSTALL = WS_ROOT / "install" / "easy_sm_core"
CORE_BUILD = WS_ROOT / "build" / "easy_sm_core"


def _strip_cpp_comments(text: str) -> str:
    """Remove // line comments and /* */ block comments before token scanning."""
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.DOTALL)
    text = re.sub(r"//.*", "", text)
    return text


def _core_e2e_bin() -> Path:
    env_bin = os.environ.get("EASY_SM_CORE_E2E_BIN")
    if env_bin:
        return Path(env_bin)
    return BUILD_DIR / "core_e2e" / "core_e2e_tests"


# ---------------------------------------------------------------------------
# Tier 1: F1 Pure C++14 Core Build & ROS Independence
# ---------------------------------------------------------------------------


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F01_01_clean_non_ros_core_colcon_build():
    """T1-F01-01: Build easy_sm_core with colcon in a ROS-stripped environment."""
    assert (CORE_INSTALL / "include" / "easy_sm" / "core").is_dir()
    assert (CORE_INSTALL / "lib" / "cmake" / "easy_sm_core" / "easy_sm_coreConfig.cmake").is_file()

    with tempfile.TemporaryDirectory(prefix="e2e_f01_01_") as tmp:
        tmp_path = Path(tmp)
        res = run_cmd(
            [
                "colcon",
                "build",
                "--base-paths",
                str(CORE_DIR),
                "--build-base",
                str(tmp_path / "build"),
                "--install-base",
                str(tmp_path / "install"),
            ],
            cwd=tmp_path,
            env=ros_stripped_env(),
            timeout=180,
        )
        assert res.returncode == 0, f"colcon build failed:\n{res.stdout}\n{res.stderr}"
        assert (tmp_path / "install" / "easy_sm_core" / "lib" / "cmake" / "easy_sm_core" / "easy_sm_coreConfig.cmake").is_file()
        assert (tmp_path / "install" / "easy_sm_core" / "include" / "easy_sm" / "core" / "state_machine.hpp").is_file()


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F01_02_package_xml_and_cmake_contract():
    """T1-F01-02: Verify easy_sm_core/package.xml and CMakeLists.txt pure C++14 contract."""
    pkg_xml = CORE_DIR / "package.xml"
    tree = ET.parse(pkg_xml)
    root = tree.getroot()

    build_type = root.findtext("./export/build_type")
    assert build_type == "cmake"

    deps = []
    for tag in ("buildtool_depend", "depend", "build_depend", "exec_depend", "test_depend"):
        for el in root.findall(f"./{tag}"):
            if el.text:
                deps.append((tag, el.text.strip()))

    assert set(deps) == {("buildtool_depend", "cmake"), ("test_depend", "gtest")}

    cmake_txt = (CORE_DIR / "CMakeLists.txt").read_text(encoding="utf-8")
    assert "cxx_std_14" in cmake_txt
    assert "easy_sm_core::easy_sm_core" in cmake_txt
    for forbidden in ("rclcpp", "ament_cmake", "rosidl", "easy_sm_msgs"):
        assert forbidden not in cmake_txt


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F01_03_pure_cpp14_header_syntax():
    """T1-F01-03: Syntax-check every public header in easy_sm/core under g++ -std=c++14."""
    headers = sorted((CORE_DIR / "include" / "easy_sm" / "core").glob("*.hpp"))
    assert len(headers) == 15
    for hdr in headers:
        res = run_cmd(
            [
                "g++",
                "-std=c++14",
                "-fsyntax-only",
                "-Wall",
                "-Wextra",
                "-x",
                "c++-header",
                "-I",
                str(CORE_DIR / "include"),
                str(hdr),
            ],
            env=ros_stripped_env(),
        )
        assert res.returncode == 0, f"Header {hdr.name} failed C++14 check:\n{res.stderr}"


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F01_04_downstream_cmake_consumer_zero_ros():
    """T1-F01-04: External CMake consumer finds easy_sm_core::easy_sm_core without ROS."""
    with tempfile.TemporaryDirectory(prefix="e2e_f01_04_") as tmp:
        tmp_path = Path(tmp)
        (tmp_path / "CMakeLists.txt").write_text(
            "cmake_minimum_required(VERSION 3.16)\n"
            "project(ext_consumer LANGUAGES CXX)\n"
            "find_package(easy_sm_core REQUIRED)\n"
            "add_executable(app main.cpp)\n"
            "target_link_libraries(app PRIVATE easy_sm_core::easy_sm_core)\n",
            encoding="utf-8",
        )
        (tmp_path / "main.cpp").write_text(
            '#include "easy_sm/core/builder.hpp"\n'
            '#include "easy_sm/core/types.hpp"\n'
            "int main() {\n"
            "  easy_sm::core::StateMachineBuilder builder;\n"
            '  builder.addLambdaState("s", [](easy_sm::core::LambdaState&) {}).setInitialState("s");\n'
            "  auto sm = builder.build();\n"
            "  return (sm && sm->start() == easy_sm::core::ErrorCode::Ok) ? 0 : 1;\n"
            "}\n",
            encoding="utf-8",
        )
        env = ros_stripped_env({"CMAKE_PREFIX_PATH": str(CORE_INSTALL)})
        cfg = run_cmd(["cmake", "-S", str(tmp_path), "-B", str(tmp_path / "b")], cwd=tmp_path, env=env)
        assert cfg.returncode == 0, cfg.stderr
        bld = run_cmd(["cmake", "--build", str(tmp_path / "b")], cwd=tmp_path, env=env)
        assert bld.returncode == 0, bld.stderr
        run = run_cmd([str(tmp_path / "b" / "app")], cwd=tmp_path, env=env)
        assert run.returncode == 0

        # 用源码接入共享库，父项目开启测试也不应强制查找 GTest
        demo_dir = CORE_DIR / "examples" / "standalone"
        # 用独立构建目录隔离已安装包的配置缓存
        build_dir = tmp_path / "demo"
        cfg = run_cmd(
            [
                "cmake", "-S", str(demo_dir), "-B", str(build_dir),
                "-DBUILD_SHARED_LIBS=ON", "-DBUILD_TESTING=ON",
                "-DCMAKE_DISABLE_FIND_PACKAGE_GTest=ON",
            ],
            env=ros_stripped_env(),
        )
        assert cfg.returncode == 0, cfg.stdout + cfg.stderr
        bld = run_cmd(
            ["cmake", "--build", str(build_dir), "--config", "Release", "--parallel", "4"],
            env=ros_stripped_env(),
        )
        assert bld.returncode == 0, bld.stdout + bld.stderr
        run = run_cmd(["ctest", "-C", "Release", "-V"], cwd=build_dir, env=ros_stripped_env())
        assert run.returncode == 0 and "idle -> running" in run.stdout, run.stdout + run.stderr


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F01_05_zero_ros_includes_and_ldd():
    """T1-F01-05: Confirm zero ROS includes in easy_sm_core and zero ROS shared libs via ldd."""
    for path in list((CORE_DIR / "include").rglob("*.hpp")) + list((CORE_DIR / "src").rglob("*.cpp")):
        code = _strip_cpp_comments(path.read_text(encoding="utf-8"))
        for token in ("rclcpp", "rosidl", "ament_", "easy_sm_msgs"):
            assert token not in code, f"Found {token} in {path}"

    bin_path = _core_e2e_bin()
    assert bin_path.is_file(), f"Missing core_e2e_tests binary at {bin_path}"
    ldd_res = run_cmd(["ldd", str(bin_path)], env=ros_stripped_env())
    assert ldd_res.returncode == 0
    for forbidden_lib in ("librclcpp", "librosidl", "librcl", "librmw", "libament"):
        assert forbidden_lib not in ldd_res.stdout


# ---------------------------------------------------------------------------
# Tier 2: F1 Boundary & Corner Cases
# ---------------------------------------------------------------------------


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F01_01_forbidden_cpp17_constructs_scan():
    """T2-F01-01: Scan easy_sm_core headers and sources for forbidden C++17 constructs."""
    patterns = [
        re.compile(r"\bstd::(any|optional|string_view|shared_mutex)\b"),
        re.compile(r"\[\[nodiscard\]\]"),
        re.compile(r"\bnamespace\s+\w+::\w+"),
    ]
    for path in list((CORE_DIR / "include").rglob("*.hpp")) + list((CORE_DIR / "src").rglob("*.cpp")):
        code = _strip_cpp_comments(path.read_text(encoding="utf-8"))
        for pat in patterns:
            m = pat.search(code)
            assert m is None, f"Forbidden C++17 construct {m.group(0)} in {path}"


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F01_02_standalone_header_self_containment():
    """T2-F01-02: Compile 15 minimal TUs each including a single header as line 1 under -pedantic-errors."""
    headers = sorted((CORE_DIR / "include" / "easy_sm" / "core").glob("*.hpp"))
    assert len(headers) == 15
    with tempfile.TemporaryDirectory(prefix="e2e_f01_02_") as tmp:
        tmp_path = Path(tmp)
        for idx, hdr in enumerate(headers):
            tu = tmp_path / f"tu_{idx}.cpp"
            tu.write_text(
                f'#include "easy_sm/core/{hdr.name}"\nint main() {{ return 0; }}\n',
                encoding="utf-8",
            )
            res = run_cmd(
                [
                    "g++",
                    "-std=c++14",
                    "-pedantic-errors",
                    "-Wall",
                    "-Wextra",
                    "-c",
                    "-I",
                    str(CORE_DIR / "include"),
                    str(tu),
                    "-o",
                    str(tmp_path / f"tu_{idx}.o"),
                ],
                env=ros_stripped_env(),
            )
            assert res.returncode == 0, f"Self-containment failed for {hdr.name}:\n{res.stderr}"


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F01_03_multi_tu_double_include_odr():
    """T2-F01-03: Link two TUs that each include all 15 headers twice to verify ODR and pragma once."""
    headers = sorted((CORE_DIR / "include" / "easy_sm" / "core").glob("*.hpp"))
    inc_block = "".join(f'#include "easy_sm/core/{h.name}"\n' for h in headers)
    with tempfile.TemporaryDirectory(prefix="e2e_f01_03_") as tmp:
        tmp_path = Path(tmp)
        (tmp_path / "tu1.cpp").write_text(
            inc_block + inc_block + "int helper_fn() { return 1; }\n",
            encoding="utf-8",
        )
        (tmp_path / "tu2.cpp").write_text(
            inc_block + inc_block + "int helper_fn();\nint main() { return helper_fn() - 1; }\n",
            encoding="utf-8",
        )
        res = run_cmd(
            [
                "g++",
                "-std=c++14",
                "-Wall",
                "-Wextra",
                "-I",
                str(CORE_INSTALL / "include"),
                str(tmp_path / "tu1.cpp"),
                str(tmp_path / "tu2.cpp"),
                str(CORE_INSTALL / "lib" / "libeasy_sm_core.a"),
                "-lpthread",
                "-o",
                str(tmp_path / "odr_test"),
            ],
            env=ros_stripped_env(),
        )
        assert res.returncode == 0, res.stderr
        assert run_cmd([str(tmp_path / "odr_test")], env=ros_stripped_env()).returncode == 0


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F01_04_cmake_cxx_std_14_propagation():
    """T2-F01-04: Consumer setting CMAKE_CXX_STANDARD 11 is upgraded by PUBLIC cxx_std_14."""
    with tempfile.TemporaryDirectory(prefix="e2e_f01_04_") as tmp:
        tmp_path = Path(tmp)
        (tmp_path / "CMakeLists.txt").write_text(
            "cmake_minimum_required(VERSION 3.16)\n"
            "project(std11_consumer LANGUAGES CXX)\n"
            "set(CMAKE_CXX_STANDARD 11)\n"
            "find_package(easy_sm_core REQUIRED)\n"
            "add_executable(app main.cpp)\n"
            "target_link_libraries(app PRIVATE easy_sm_core::easy_sm_core)\n",
            encoding="utf-8",
        )
        (tmp_path / "main.cpp").write_text(
            '#include "easy_sm/core/types.hpp"\n'
            "static_assert(__cplusplus >= 201402L, \"cxx_std_14 did not propagate\");\n"
            "int main() { return 0; }\n",
            encoding="utf-8",
        )
        env = ros_stripped_env({"CMAKE_PREFIX_PATH": str(CORE_INSTALL)})
        assert run_cmd(["cmake", "-S", str(tmp_path), "-B", str(tmp_path / "b")], env=env).returncode == 0
        bld = run_cmd(["cmake", "--build", str(tmp_path / "b")], env=env)
        assert bld.returncode == 0, bld.stderr


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F01_05_cpp17_consumer_abi_linking():
    """T2-F01-05: C++17 consumer links C++14-built easy_sm_core cleanly."""
    with tempfile.TemporaryDirectory(prefix="e2e_f01_05_") as tmp:
        tmp_path = Path(tmp)
        (tmp_path / "consumer17.cpp").write_text(
            '#include "easy_sm/core/blackboard.hpp"\n'
            '#include "easy_sm/core/builder.hpp"\n'
            '#include "easy_sm/core/cancel_token.hpp"\n'
            "int main() {\n"
            "  auto bb = easy_sm::core::Blackboard::createRoot();\n"
            '  bb->set<int>("x", 12);\n'
            "  easy_sm::core::CancelSource cs(1);\n"
            "  easy_sm::core::StateMachineBuilder b;\n"
            '  b.addLambdaState("s", [](easy_sm::core::LambdaState&) {}).setInitialState("s");\n'
            "  auto sm = b.build();\n"
            "  return (sm && sm->start() == easy_sm::core::ErrorCode::Ok && !cs.token().isCancelled()) ? 0 : 1;\n"
            "}\n",
            encoding="utf-8",
        )
        res = run_cmd(
            [
                "g++",
                "-std=c++17",
                "-Wall",
                "-Wextra",
                "-I",
                str(CORE_INSTALL / "include"),
                str(tmp_path / "consumer17.cpp"),
                str(CORE_INSTALL / "lib" / "libeasy_sm_core.a"),
                "-lpthread",
                "-o",
                str(tmp_path / "consumer17"),
            ],
            env=ros_stripped_env(),
        )
        assert res.returncode == 0, res.stderr
        assert run_cmd([str(tmp_path / "consumer17")], env=ros_stripped_env()).returncode == 0


# ---------------------------------------------------------------------------
# Tier 1: F10 easy_sm_core C++14 GTest Suite
# ---------------------------------------------------------------------------


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F10_01_colcon_test_core():
    """T1-F10-01: Execute colcon test --packages-select easy_sm_core and verify 0 failures."""
    res = run_cmd(["colcon", "test", "--packages-select", "easy_sm_core"], timeout=180)
    assert res.returncode == 0, f"colcon test failed:\n{res.stdout}\n{res.stderr}"
    tr = run_cmd(["colcon", "test-result", "--test-result-base", "build/easy_sm_core", "--all"])
    assert tr.returncode == 0, tr.stdout
    assert "0 errors, 0 failures" in tr.stdout


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F10_02_ctest_core():
    """T1-F10-02: Execute ctest directly in build/easy_sm_core."""
    assert CORE_BUILD.is_dir()
    res = run_cmd(["ctest", "--test-dir", str(CORE_BUILD), "--output-on-failure"], env=ros_stripped_env())
    assert res.returncode == 0, f"ctest failed:\n{res.stdout}\n{res.stderr}"
    assert "100% tests passed, 0 tests failed" in res.stdout


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F10_03_test_sources_cpp14_compliant():
    """T1-F10-03: Syntax-check easy_sm_core/test/*.cpp strictly under -std=c++14."""
    test_files = sorted((CORE_DIR / "test").glob("*.cpp"))
    assert len(test_files) >= 1
    for tf in test_files:
        res = run_cmd(
            [
                "g++",
                "-std=c++14",
                "-fsyntax-only",
                "-Wall",
                "-Wextra",
                "-I",
                str(CORE_DIR / "include"),
                str(tf),
            ],
            env=ros_stripped_env(),
        )
        assert res.returncode == 0, f"Test file {tf.name} failed C++14 check:\n{res.stderr}"


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F10_04_gtest_list_covers_f2_to_f9():
    """T1-F10-04: Verify easy_sm_core GTest binaries list cases covering F2-F9."""
    test_bins = sorted(p for p in CORE_BUILD.glob("test_*") if p.is_file() and os.access(p, os.X_OK))
    assert len(test_bins) >= 1
    combined_listing = ""
    for tb in test_bins:
        res = run_cmd([str(tb), "--gtest_list_tests"], env=ros_stripped_env())
        assert res.returncode == 0
        combined_listing += res.stdout + "\n"
    for keyword in ("Clock", "Logger", "Cancel", "Blackboard", "Hsm", "History", "Preempt", "Builder"):
        assert re.search(keyword, combined_listing, re.IGNORECASE), f"Missing coverage keyword {keyword}"


@pytest.mark.tier1
@pytest.mark.core_idl
def test_T1_F10_05_gtest_repeat_shuffle():
    """T1-F10-05: Execute easy_sm_core test binaries with --gtest_repeat=3 --gtest_shuffle."""
    test_bins = sorted(p for p in CORE_BUILD.glob("test_*") if p.is_file() and os.access(p, os.X_OK))
    assert len(test_bins) >= 1
    for tb in test_bins:
        res = run_cmd([str(tb), "--gtest_repeat=3", "--gtest_shuffle"], env=ros_stripped_env(), timeout=120)
        assert res.returncode == 0, f"{tb.name} failed shuffled repeat:\n{res.stdout}\n{res.stderr}"


# ---------------------------------------------------------------------------
# Tier 2: F10 Boundary & Sanitizer Audits
# ---------------------------------------------------------------------------


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F10_01_asan_ubsan():
    """T2-F10-01: Build and run easy_sm_core unit tests with ASan + UBSan."""
    with tempfile.TemporaryDirectory(prefix="e2e_asan_") as tmp:
        bdir = Path(tmp) / "build"
        env = ros_stripped_env()
        cfg = run_cmd(
            [
                "cmake",
                "-S",
                str(CORE_DIR),
                "-B",
                str(bdir),
                "-DCMAKE_BUILD_TYPE=RelWithDebInfo",
                "-DCMAKE_CXX_FLAGS=-fsanitize=address,undefined -fno-omit-frame-pointer",
                "-DCMAKE_EXE_LINKER_FLAGS=-fsanitize=address,undefined",
            ],
            env=env,
        )
        assert cfg.returncode == 0, cfg.stderr
        bld = run_cmd(["cmake", "--build", str(bdir), f"-j{os.cpu_count() or 2}"], env=env, timeout=180)
        assert bld.returncode == 0, bld.stderr
        tst = run_cmd(["ctest", "--test-dir", str(bdir), "--output-on-failure"], env=env, timeout=180)
        assert tst.returncode == 0, f"ASan/UBSan ctest failed:\n{tst.stdout}\n{tst.stderr}"


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F10_02_tsan():
    """T2-F10-02: Build and run easy_sm_core unit tests with ThreadSanitizer."""
    with tempfile.TemporaryDirectory(prefix="e2e_tsan_") as tmp:
        bdir = Path(tmp) / "build"
        env = ros_stripped_env()
        cfg = run_cmd(
            [
                "cmake",
                "-S",
                str(CORE_DIR),
                "-B",
                str(bdir),
                "-DCMAKE_BUILD_TYPE=RelWithDebInfo",
                "-DCMAKE_CXX_FLAGS=-fsanitize=thread",
                "-DCMAKE_EXE_LINKER_FLAGS=-fsanitize=thread",
            ],
            env=env,
        )
        assert cfg.returncode == 0, cfg.stderr
        bld = run_cmd(["cmake", "--build", str(bdir), f"-j{os.cpu_count() or 2}"], env=env, timeout=180)
        assert bld.returncode == 0, bld.stderr
        tst = run_cmd(
            ["setarch", "x86_64", "-R", "ctest", "--test-dir", str(bdir), "--output-on-failure"],
            env=env,
            timeout=180,
        )
        assert tst.returncode == 0, f"TSan ctest failed:\n{tst.stdout}\n{tst.stderr}"


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F10_03_werror_zero_warning_build():
    """T2-F10-03: Build easy_sm_core and unit tests with -Wall -Wextra -Wpedantic -Werror."""
    with tempfile.TemporaryDirectory(prefix="e2e_werror_") as tmp:
        bdir = Path(tmp) / "build"
        env = ros_stripped_env()
        cfg = run_cmd(
            [
                "cmake",
                "-S",
                str(CORE_DIR),
                "-B",
                str(bdir),
                "-DCMAKE_CXX_FLAGS=-Wall -Wextra -Wpedantic -Werror",
            ],
            env=env,
        )
        assert cfg.returncode == 0, cfg.stderr
        bld = run_cmd(["cmake", "--build", str(bdir), f"-j{os.cpu_count() or 2}"], env=env, timeout=180)
        assert bld.returncode == 0, bld.stderr


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F10_04_negative_path_unit_assertions():
    """T2-F10-04: Confirm unit test suite contains and passes negative/boundary error-path assertions."""
    test_sources = "\n".join(p.read_text(encoding="utf-8") for p in (CORE_DIR / "test").glob("*.cpp"))
    for token in ("QueueFull", "PreemptRejected", "TransitionRejected", "StateNotFound", "postEventIfCurrent"):
        assert token in test_sources, f"Negative-path assertion {token} missing in easy_sm_core/test"

    res = run_cmd(["ctest", "--test-dir", str(CORE_BUILD), "--output-on-failure"], env=ros_stripped_env())
    assert res.returncode == 0


@pytest.mark.tier2
@pytest.mark.core_idl
def test_T2_F10_05_cold_cache_non_ros_rebuild():
    """T2-F10-05: Cold-cache colcon build + colcon test in an isolated clean workspace."""
    with tempfile.TemporaryDirectory(prefix="e2e_cold_") as tmp:
        ws = Path(tmp)
        src_pkg = ws / "src" / "easy_sm_core"
        shutil.copytree(CORE_DIR, src_pkg)
        env = ros_stripped_env()
        bld = run_cmd(["colcon", "build", "--packages-select", "easy_sm_core"], cwd=ws, env=env, timeout=180)
        assert bld.returncode == 0, bld.stderr
        tst = run_cmd(["colcon", "test", "--packages-select", "easy_sm_core"], cwd=ws, env=env, timeout=180)
        assert tst.returncode == 0, tst.stderr
        res = run_cmd(["colcon", "test-result", "--all"], cwd=ws, env=env)
        assert res.returncode == 0, res.stdout


# ---------------------------------------------------------------------------
# Tier 3 / Tier 4 Standalone g++ -std=c++14 + ldd Gates (E2E-T3-10, E2E-T4-04)
# ---------------------------------------------------------------------------


@pytest.mark.tier3
@pytest.mark.core_idl
def test_E2E_T3_10_standalone_gpp14_werror_and_ldd():
    """E2E-T3-10: Compile standalone C++14 app with -Werror linking easy_sm_core and verify zero ROS linkage."""
    with tempfile.TemporaryDirectory(prefix="e2e_t3_10_") as tmp:
        tmp_path = Path(tmp)
        (tmp_path / "app.cpp").write_text(
            '#include <cassert>\n'
            '#include <string>\n'
            '#include "easy_sm/core/blackboard.hpp"\n'
            '#include "easy_sm/core/builder.hpp"\n'
            "struct Waypoint2D { double x; double y; };\n"
            "int main() {\n"
            "  easy_sm::core::Blackboard::registerSerializer<Waypoint2D>(\n"
            '      [](const Waypoint2D& w) { return std::to_string(static_cast<int>(w.x)) + "," + std::to_string(static_cast<int>(w.y)); });\n'
            "  auto root = easy_sm::core::Blackboard::createRoot();\n"
            '  root->set<Waypoint2D>("wp", Waypoint2D{1.5, -2.0});\n'
            "  auto child = root->createChildScope();\n"
            '  child->set<int>("k", 7);\n'
            "  auto full = child->dumpSummary(true);\n"
            "  auto local = child->dumpSummary(false);\n"
            '  assert(full.count("wp") == 1 && full.count("k") == 1);\n'
            '  assert(local.count("wp") == 0 && local.count("k") == 1);\n'
            "  return 0;\n"
            "}\n",
            encoding="utf-8",
        )
        env = ros_stripped_env()
        out_bin = tmp_path / "standalone_t3_10"
        res = run_cmd(
            [
                "g++",
                "-std=c++14",
                "-Wall",
                "-Wextra",
                "-Wpedantic",
                "-Werror",
                "-I",
                str(CORE_INSTALL / "include"),
                str(tmp_path / "app.cpp"),
                str(CORE_INSTALL / "lib" / "libeasy_sm_core.a"),
                "-lpthread",
                "-o",
                str(out_bin),
            ],
            env=env,
        )
        assert res.returncode == 0, res.stderr
        assert run_cmd([str(out_bin)], env=env).returncode == 0
        ldd_res = run_cmd(["ldd", str(out_bin)], env=env)
        assert ldd_res.returncode == 0
        for forbidden in ("librcl", "librmw", "librosidl", "libament"):
            assert forbidden not in ldd_res.stdout


@pytest.mark.tier4
@pytest.mark.core_idl
def test_E2E_T4_04_standalone_embedded_ldd_gate():
    """E2E-T4-04: Verify core_e2e_tests C++14 embedded scenario binary has zero ROS shared library linkage."""
    bin_path = _core_e2e_bin()
    assert bin_path.is_file()
    ldd_res = run_cmd(["ldd", str(bin_path)], env=ros_stripped_env())
    assert ldd_res.returncode == 0
    for forbidden in ("librcl", "librmw", "librosidl", "libament"):
        assert forbidden not in ldd_res.stdout
    run_res = run_cmd(
        [str(bin_path), "--gtest_filter=Tier4_CoreScenarios.E2E_T4_04_PureCpp14EmbeddedMissionController"],
        env=ros_stripped_env(),
    )
    assert run_res.returncode == 0, run_res.stdout
