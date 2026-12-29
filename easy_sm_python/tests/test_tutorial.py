"""核对中文教程的独立程序、预期输出和可下载的巡检示例"""

import re
import subprocess
import sys
from pathlib import Path

import pytest

# 仓库和解压后的源码包共享同一目录结构
root = Path(__file__).resolve().parents[2]
# 只提取教程中成对出现的程序和控制台输出，跳过安装指令及状态图
tutorial = (root / "docs" / "python_tutorial.md").read_text(encoding="utf-8")
blocks = re.findall(r"^```(python|text)\n(.*?)^```$", tutorial, re.MULTILINE | re.DOTALL)


def test_tutorial_structure():
    """确保所有 Python 示例都有对应输出，巡检脚本与文中完整源代码一致"""
    kinds = [kind for kind, _ in blocks]  # 输入程序与预期输出的排列顺序
    assert kinds and kinds == ["python", "text"] * (len(blocks) // 2)
    programs = {body.strip() for kind, body in blocks if kind == "python"}  # 教程中的独立程序
    for name in ("resume_patrol.py", "mission.py"):
        script = root / "easy_sm_python" / "examples" / name  # 供读者直接下载运行的脚本
        assert script.read_text(encoding="utf-8").strip() in programs


@pytest.mark.parametrize("lesson", range(1, len(blocks) // 2 + 1))
def test_tutorial_output(lesson, tmp_path):
    """逐个在空目录中执行文档示例，确保无需源码目录或上一节的变量"""
    index = (lesson - 1) * 2  # 将从一开始的示例编号换算为程序块下标
    script = tmp_path / "lesson.py"  # 模拟读者独立保存的程序
    script.write_text(blocks[index][1], encoding="utf-8")
    expected = blocks[index + 1][1]  # 紧随示例的预期输出
    # 显式指定 UTF-8，保证不同平台的中文输出一致
    result = subprocess.run(
        [sys.executable, "-I", "-X", "utf8", str(script)],
        check=False,
        cwd=tmp_path,
        capture_output=True,
        encoding="utf-8",
        timeout=15,
    )
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == expected.splitlines()
