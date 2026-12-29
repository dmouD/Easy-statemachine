"""由 Easy-statemachine C++ 核心驱动的 Python 分层状态机"""

from ._machine import Context, Machine

# 提供给应用程序的稳定入口
__all__ = ["Context", "Machine"]
