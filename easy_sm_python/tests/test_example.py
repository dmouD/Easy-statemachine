"""使用实际安装的包运行随源码发布的示例"""

import subprocess
import sys
from pathlib import Path


def test_patrol_script(tmp_path):
    """隔离当前目录及 Python 搜索路径，确保示例只依赖安装包"""
    script = Path(__file__).resolve().parents[1] / "examples" / "patrol.py"  # 随包示例
    result = subprocess.run(
        [sys.executable, "-I", str(script)],
        cwd=tmp_path,
        text=True,
        capture_output=True,
        check=True,
        timeout=15,
    )
    assert result.stdout.splitlines() == [
        "patrol/moving",
        "patrol/inspecting",
        "charging",
        "patrol/inspecting",
        "estop",
    ]
