import re
import tempfile
from pathlib import Path

import pytest

from conftest import WS_ROOT, ros_stripped_env, run_cmd


REQUIRED_DOCS = [
    WS_ROOT / "README.md",
    WS_ROOT / "docs" / "architecture.md",
    WS_ROOT / "docs" / "core_api.md",
    WS_ROOT / "docs" / "ros2_interface.md",
    WS_ROOT / "docs" / "extension_guide.md",
]

CPP_PACKAGES = ["easy_sm_core", "easy_sm_ros", "easy_sm_examples"]


def _all_cpp_files(packages):
    files = []
    for pkg in packages:
        pkg_dir = WS_ROOT / pkg
        if not pkg_dir.is_dir():
            continue
        for sub in ("include", "src", "test"):
            d = pkg_dir / sub
            if d.is_dir():
                files.extend(sorted(d.rglob("*.hpp")))
                files.extend(sorted(d.rglob("*.h")))
                files.extend(sorted(d.rglob("*.cpp")))
    return files


def _strip_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.DOTALL)
    text = re.sub(r"//.*", "", text)
    return text


def _heading_anchors(md_text: str):
    anchors = set()
    for line in md_text.splitlines():
        m = re.match(r"^\s{0,3}#{1,6}\s+(.+?)\s*$", line)
        if not m:
            continue
        title = re.sub(r"[`*_~]", "", m.group(1)).strip().lower()
        slug = re.sub(r"[^\w\u4e00-\u9fff\- ]+", "", title).replace(" ", "-")
        anchors.add(slug)
    return anchors


def _audit_agent_md_style(files):
    class_re = re.compile(r"^\s*(?:class|struct|enum(?:\s+class)?)\s+([A-Za-z_]\w*)\b")
    pascal_re = re.compile(r"^[A-Z][A-Za-z0-9]*$")
    var_re = re.compile(
        r"^\s*(?:const\s+|static\s+|mutable\s+|constexpr\s+)*"
        r"(?:int|bool|double|float|char|std::\w+|size_t|uint\d+_t|int\d+_t|StateId|EventId|ExecutionEpoch|TimePoint|Duration|ErrorCode|EventPriority|HistoryMode|TransitionKind)\s+"
        r"([A-Za-z_]\w*)\s*(?:=|;|\[|\{)"
    )
    snake_re = re.compile(r"^[a-z][a-z0-9_]*_?$")
    cjk_re = re.compile(r"[\u4e00-\u9fff]")

    violations = []
    for fpath in files:
        lines = fpath.read_text(encoding="utf-8").splitlines()
        for idx, line in enumerate(lines, start=1):
            # Trailing period check on // comments
            cm = re.search(r"//(.*)$", line)
            if cm:
                comment_body = cm.group(1).rstrip()
                if comment_body.endswith("。") or comment_body.endswith("."):
                    violations.append(f"{fpath}:{idx}: trailing period in comment: {comment_body}")

            # Class/struct/enum UpperCamelCase
            stripped_line = re.sub(r"//.*", "", line)
            m_cls = class_re.match(stripped_line)
            if m_cls:
                name = m_cls.group(1)
                if not pascal_re.match(name):
                    violations.append(f"{fpath}:{idx}: non-UpperCamelCase type '{name}'")

            # Simple variable snake_case + Chinese comment proximity check
            m_var = var_re.match(stripped_line)
            if m_var:
                vname = m_var.group(1)
                if not snake_re.match(vname):
                    violations.append(f"{fpath}:{idx}: non-snake_case variable '{vname}'")
                window = "\n".join(lines[max(0, idx - 3) : idx])
                if not cjk_re.search(window):
                    violations.append(f"{fpath}:{idx}: missing Chinese comment for variable '{vname}'")
    return violations


# ---------------------------------------------------------------------------
# Tier 1: F17 Documentation & Style Audit
# ---------------------------------------------------------------------------


@pytest.mark.tier1
def test_T1_F17_01_required_docs_present():
    """T1-F17-01: Verify README.md and all 4 docs/*.md exist, are non-empty UTF-8, and have headings."""
    for doc in REQUIRED_DOCS:
        assert doc.is_file(), f"Missing required doc: {doc}"
        content = doc.read_text(encoding="utf-8")
        assert len(content.strip()) > 100, f"Doc appears empty/stub: {doc}"
        assert re.search(r"^#\s+\S+", content, re.MULTILINE), f"Missing top-level heading in {doc}"


@pytest.mark.tier1
def test_T1_F17_02_markdown_relative_links_valid():
    """T1-F17-02: Verify all relative Markdown links and heading anchors resolve."""
    link_re = re.compile(r"\[[^\]]+\]\(([^)]+)\)")
    anchor_cache = {d.resolve(): _heading_anchors(d.read_text(encoding="utf-8")) for d in REQUIRED_DOCS}
    for doc in REQUIRED_DOCS:
        text = doc.read_text(encoding="utf-8")
        for target in link_re.findall(text):
            if target.startswith(("http://", "https://", "mailto:")):
                continue
            path_part, _, frag = target.partition("#")
            if not path_part:
                assert frag.lower() in anchor_cache[doc.resolve()], f"Broken anchor #{frag} in {doc}"
                continue
            resolved = (doc.parent / path_part).resolve()
            assert resolved.exists(), f"Broken link '{target}' in {doc}"
            if frag and resolved in anchor_cache:
                assert frag.lower() in anchor_cache[resolved], f"Broken anchor '{target}' in {doc}"


@pytest.mark.tier1
def test_T1_F17_03_docs_api_and_idl_consistency():
    """T1-F17-03: Verify docs match public core/ros APIs and all 9 easy_sm_msgs IDLs."""
    core_doc = (WS_ROOT / "docs" / "core_api.md").read_text(encoding="utf-8")
    ros_doc = (WS_ROOT / "docs" / "ros2_interface.md").read_text(encoding="utf-8")

    for sym in ("StateMachine", "StateMachineBuilder", "switchTaskAsync", "availableEvents", "registeredStates", "Blackboard", "CancelToken"):
        assert sym in core_doc, f"Symbol {sym} missing from docs/core_api.md"

    for sym in ("RosNodeInterfaces", "RosStateMachineBridge", "RosActionState", "RosServiceState", "RosClock", "RosLogger"):
        assert sym in ros_doc, f"Symbol {sym} missing from docs/ros2_interface.md"

    msgs_dir = WS_ROOT / "easy_sm_msgs"
    for idl in list((msgs_dir / "msg").glob("*.msg")) + list((msgs_dir / "srv").glob("*.srv")) + list((msgs_dir / "action").glob("*.action")):
        assert idl.stem in ros_doc, f"IDL {idl.name} missing from docs/ros2_interface.md"


@pytest.mark.tier1
def test_T1_F17_04_agent_md_naming_compliance():
    """T1-F17-04: Verify UpperCamelCase classes and snake_case variables across C++ packages."""
    files = _all_cpp_files(CPP_PACKAGES)
    assert len(files) >= 1
    violations = [v for v in _audit_agent_md_style(files) if "non-UpperCamelCase" in v or "non-snake_case" in v]
    assert not violations, "Naming violations:\n" + "\n".join(violations[:20])


@pytest.mark.tier1
def test_T1_F17_05_chinese_comments_and_mermaid_syntax():
    """T1-F17-05: Verify Chinese comments on declarations and valid Mermaid blocks in docs."""
    files = _all_cpp_files(CPP_PACKAGES)
    violations = [v for v in _audit_agent_md_style(files) if "missing Chinese comment" in v]
    assert not violations, "Comment violations:\n" + "\n".join(violations[:20])

    mermaid_re = re.compile(r"```mermaid\s*\n(.*?)```", re.DOTALL)
    valid_headers = ("flowchart", "graph", "sequenceDiagram", "classDiagram", "stateDiagram")
    for doc in REQUIRED_DOCS:
        for block in mermaid_re.findall(doc.read_text(encoding="utf-8")):
            first_line = next((ln.strip() for ln in block.splitlines() if ln.strip()), "")
            assert first_line.startswith(valid_headers), f"Invalid Mermaid header '{first_line}' in {doc}"


# ---------------------------------------------------------------------------
# Tier 2: F12 ABI Leak & F17 Style/Doc Boundary Cases
# ---------------------------------------------------------------------------


@pytest.mark.tier2
def test_T2_F12_04_easy_sm_ros_no_cpp17_abi_leak():
    """T2-F12-04: Scan easy_sm_ros public headers to confirm no C++17 STL types leak across core boundary."""
    ros_inc = WS_ROOT / "easy_sm_ros" / "include" / "easy_sm_ros"
    assert ros_inc.is_dir()
    for hdr in ros_inc.glob("*.hpp"):
        code = _strip_comments(hdr.read_text(encoding="utf-8"))
        for bad in ("std::any", "std::optional", "std::string_view"):
            assert bad not in code, f"Forbidden C++17 type {bad} in {hdr}"


@pytest.mark.tier2
def test_T2_F17_01_no_trailing_periods_in_cpp_comments():
    """T2-F17-01: Scan all C++ files for trailing '.' or '。' on comments."""
    files = _all_cpp_files(CPP_PACKAGES)
    violations = [v for v in _audit_agent_md_style(files) if "trailing period" in v]
    assert not violations, "Trailing period violations:\n" + "\n".join(violations[:20])


@pytest.mark.tier2
def test_T2_F17_02_all_declarations_have_chinese_comments():
    """T2-F17-02: Verify every variable/function area carries Chinese characters in comments."""
    files = _all_cpp_files(CPP_PACKAGES)
    violations = [v for v in _audit_agent_md_style(files) if "missing Chinese comment" in v]
    assert not violations, "Missing Chinese comment violations:\n" + "\n".join(violations[:20])


@pytest.mark.tier2
def test_T2_F17_03_obsolete_interface_doc_not_populated():
    """T2-F17-03: Ensure docs/接口文档.md is not populated/referenced and all 4 required docs exist."""
    legacy = WS_ROOT / "docs" / "接口文档.md"
    if legacy.exists():
        assert legacy.stat().st_size == 0, "docs/接口文档.md should not be populated"
    for doc in REQUIRED_DOCS:
        assert doc.is_file()
        assert "接口文档.md" not in doc.read_text(encoding="utf-8")


@pytest.mark.tier2
def test_T2_F17_04_core_api_doc_snippets_cpp14_dry_run():
    """T2-F17-04: Dry-check C++14 compliance of easy_sm_core headers referenced in docs/core_api.md."""
    core_doc = (WS_ROOT / "docs" / "core_api.md").read_text(encoding="utf-8")
    for forbidden in ("std::optional", "std::any", "std::string_view", "[[nodiscard]]"):
        assert forbidden not in core_doc
    for hdr in sorted((WS_ROOT / "easy_sm_core" / "include" / "easy_sm" / "core").glob("*.hpp")):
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
                str(WS_ROOT / "easy_sm_core" / "include"),
                str(hdr),
            ],
            env=ros_stripped_env(),
        )
        assert res.returncode == 0, res.stderr


@pytest.mark.tier2
def test_T2_F17_05_markdown_fences_and_no_local_file_urls():
    """T2-F17-05: Ensure balanced code fences and zero leaked file:///home/ links in docs."""
    for doc in REQUIRED_DOCS:
        text = doc.read_text(encoding="utf-8")
        fence_count = len(re.findall(r"^```", text, re.MULTILINE))
        assert fence_count % 2 == 0, f"Unclosed code fence in {doc}"
        assert "file:///home/" not in text, f"Local machine file:// link leaked in {doc}"


# ---------------------------------------------------------------------------
# Tier 3 & Tier 4 Audit Gates (E2E-T3-19, E2E-T3-20, E2E-T4-09)
# ---------------------------------------------------------------------------


@pytest.mark.tier3
def test_E2E_T3_19_docs_idl_consistency_and_links():
    """E2E-T3-19: Full docs-vs-IDL, Mermaid syntax, relative link, and legacy doc guard audit."""
    test_T1_F17_01_required_docs_present()
    test_T1_F17_02_markdown_relative_links_valid()
    test_T1_F17_03_docs_api_and_idl_consistency()
    test_T1_F17_05_chinese_comments_and_mermaid_syntax()
    test_T2_F17_03_obsolete_interface_doc_not_populated()


@pytest.mark.tier3
def test_E2E_T3_20_workspace_boundary_and_agent_md_audit():
    """E2E-T3-20: Cross-package boundary isolation, C++14 check, and AGENT.md audit across all 4 packages."""
    core_pkg = (WS_ROOT / "easy_sm_core" / "package.xml").read_text(encoding="utf-8")
    core_cmake = (WS_ROOT / "easy_sm_core" / "CMakeLists.txt").read_text(encoding="utf-8")
    for tok in ("rclcpp", "ament", "rosidl", "easy_sm_msgs", "nav2_msgs"):
        assert tok not in core_pkg and tok not in core_cmake

    msgs_cpp = list((WS_ROOT / "easy_sm_msgs").rglob("*.cpp")) + list((WS_ROOT / "easy_sm_msgs").rglob("*.hpp"))
    assert msgs_cpp == []

    test_T2_F12_04_easy_sm_ros_no_cpp17_abi_leak()
    test_T1_F17_04_agent_md_naming_compliance()
    test_T2_F17_01_no_trailing_periods_in_cpp_comments()


@pytest.mark.tier4
def test_E2E_T4_09_full_release_acceptance_audit():
    """E2E-T4-09: Full repository acceptance gate (colcon build/test 4 pkgs, C++14, AGENT.md, docs)."""
    bld = run_cmd(
        ["colcon", "build", "--packages-select", "easy_sm_core", "easy_sm_msgs", "easy_sm_ros", "easy_sm_examples"],
        timeout=300,
    )
    assert bld.returncode == 0, bld.stderr

    tst = run_cmd(
        ["colcon", "test", "--packages-select", "easy_sm_core", "easy_sm_msgs", "easy_sm_ros", "easy_sm_examples"],
        timeout=300,
    )
    assert tst.returncode == 0, tst.stderr

    res = run_cmd(["colcon", "test-result", "--all"])
    assert res.returncode == 0, res.stdout
    assert "0 errors, 0 failures" in res.stdout

    test_E2E_T3_19_docs_idl_consistency_and_links()
    test_E2E_T3_20_workspace_boundary_and_agent_md_audit()
