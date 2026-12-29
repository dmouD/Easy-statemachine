"""原生模块提供给 Python 包内部的类型签名"""

from collections.abc import Callable

class Engine:
    """由 Python 独占的核心状态机"""

    # 根据节点和边表构建指定容量的实例
    def __init__(
        self,
        initial: str,
        nodes: list[tuple[str, str, str, str, int]],
        edges: list[tuple[str, str, str, int]],
        capacity: int,
        trace_limit: int,
        /,
    ) -> None: ...
    # 查询是否接受事件
    @property
    def running(self) -> bool: ...
    # 读取叶子名，未启动时为空字符串
    @property
    def state(self) -> str: ...
    # 获取带根节点的已发布状态路径
    @property
    def path(self) -> list[str]: ...
    # 一次读取运行标志、活跃路径、驻留秒数和可用事件
    def status(self) -> tuple[bool, list[str], float, list[str]]: ...
    # 取出本批已记录的转移，同时清空原生缓冲区
    def take_trace(self) -> list[tuple[float, str, str, str, bool, str, float]] | None: ...
    # 仅提交普通事件
    def post(self, event: str, ticket: object, /) -> None: ...
    # 提交协作或强制任务切换
    def switch_task(self, target: str, force: bool, ticket: object, /) -> None: ...
    # 临时绑定分发器并执行一次核心操作
    def drive(self, operation: str, callback: Callable[..., object], /) -> str: ...
    # 导出原生状态图
    def graph(self, format: str, /) -> str: ...
