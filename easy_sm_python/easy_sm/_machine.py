"""易用的状态机入口、生命周期装饰器和回调上下文"""

from __future__ import annotations

import inspect
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass, field
from threading import Lock
from typing import Any, TypeVar
from weakref import ReferenceType, WeakKeyDictionary, ref

from ._definition import Definition, Transitions, event_name
from ._native import Engine

# 装饰器原样返回传入的函数，保留原有参数和返回类型
Handler = TypeVar("Handler", bound=Callable[..., Any])


@dataclass(frozen=True, slots=True)
class Context:
    """一次回调的状态快照，事件参数与跨状态共享的数据相互独立"""

    state: str  # 正在执行回调的状态完整名称
    path: list[str]  # 回调发生时从顶层到当前活跃叶子的完整名称列表
    event: str | None  # 触发本次转移的事件，启动和更新时为空
    params: dict[str, Any]  # 当前事件携带的关键字参数
    data: dict[str, Any]  # 与所属状态机共用的可变字典
    dt: float  # 自上次更新以来的秒数，进入和退出时为零
    elapsed: float  # 此状态已持续的秒数
    epoch: int  # 核心为本次进入状态分配的执行世代号
    _owner: ReferenceType[Machine] = field(repr=False, compare=False)  # 不延长状态机寿命

    def post(self, event: str, /, **params: Any) -> None:
        """仅在当前回调内投递事件，保存的旧快照不能重新启动状态机"""
        owner = self._owner()  # 临时保留所属机器，防止投递期间释放
        if owner is None or owner._active_context is not self or not owner.running:
            raise RuntimeError("Context.post() requires an active callback on a running machine")
        owner.post(event, **params)


class Ticket:
    """由核心事件黑板持有的弱键，使参数随出队、丢弃或停止自动释放"""

    __slots__ = ("__weakref__",)  # 不从核心队列反向持有参数或状态机


def _takes_context(handler: Callable[..., Any]) -> bool:
    """注册时判定回调的调用方式，禁止用重试掩盖用户函数内部的异常"""
    if any(
        check(handler)
        for check in (
            inspect.iscoroutinefunction,
            inspect.isasyncgenfunction,
            inspect.isgeneratorfunction,
        )
    ):
        raise TypeError("Callbacks must be synchronous non-generator functions")
    signature = inspect.signature(handler)  # 检查绑定后的实际签名
    try:
        signature.bind(None)
    except TypeError:
        try:
            signature.bind()
        except TypeError as error:
            raise TypeError("A callback must accept zero arguments or one context") from error
        return False
    return True


class Machine:
    """以初始状态和可选的转移表定义状态机，首次驱动时启动 C++ 核心"""

    def __init__(
        self,
        initial: str,
        transitions: Transitions | None = None,
        *,
        max_queue_size: int = 256,
    ):
        """准备声明及共享数据，在首次启动前允许继续注册转移和装饰器"""
        if type(max_queue_size) is not int or max_queue_size < 1:
            raise ValueError("max_queue_size must be a positive integer")
        self.data: dict[str, Any] = {}  # 所有回调共享，停止和重置时保留
        self._definition = Definition(initial, transitions)  # 尚未运行的状态图
        self._capacity = max_queue_size  # 原生事件队列容量
        self._engine: Engine | None = None  # 首次驱动时创建的核心引擎
        self._driver = Lock()  # 防止并发或递归进入核心生命周期
        self._active_context: Context | None = None  # 仅当回调执行时允许通过该快照发事件
        # 按阶段和完整状态名保存有序的回调及对应调用方式
        self._handlers: dict[tuple[str, str], list[tuple[Callable[..., Any], bool]]] = {}
        # 参数保存在 Python 可回收的对象图里，只有对应核心事件持有强键
        self._params: WeakKeyDictionary[Ticket, dict[str, Any]] = WeakKeyDictionary()

    @property
    def running(self) -> bool:
        """判断状态机是否正在运行"""
        return self._engine is not None and self._engine.running

    @property
    def path(self) -> list[str]:
        """返回已生效的活跃路径快照，省略隐式根节点"""
        return self._engine.path[1:] if self._engine is not None else []

    @property
    def state(self) -> str | None:
        """返回当前叶子的完整状态名，尚未启动或已停止时为空"""
        path = self.path  # 只读一次快照，避免跨线程读取两个不同的路径
        return path[-1] if path else None

    def _check_editable(self) -> None:
        """在构建后拒绝无法同步到原生引擎的新声明"""
        if self._engine is not None or self._driver.locked():
            raise RuntimeError("Register states, transitions and callbacks before starting")

    def on(self, source: str, event: str, target: str) -> Machine:
        """添加一条转移，允许使用星号作为全局源状态并支持连续注册"""
        self._check_editable()
        self._definition.on(source, event, target)
        return self

    def _decorator(self, phase: str, state: str) -> Callable[[Handler], Handler]:
        """生成进入、更新和退出阶段共用的注册装饰器"""

        def register(handler: Handler) -> Handler:
            """登记调用方式并返回原函数，以便叠加多个状态装饰器"""
            takes_context = _takes_context(handler)  # 是否向当前函数传入上下文
            self._check_editable()
            self._definition.add_state(state)
            self._handlers.setdefault((phase, state), []).append((handler, takes_context))
            return handler

        return register

    def enter(self, state: str) -> Callable[[Handler], Handler]:
        """注册进入指定状态时执行的函数"""
        return self._decorator("enter", state)

    def exit(self, state: str) -> Callable[[Handler], Handler]:
        """注册退出指定状态时执行的函数"""
        return self._decorator("exit", state)

    def update(self, state: str) -> Callable[[Handler], Handler]:
        """注册周期更新函数，返回字符串时投递受当前执行世代保护的事件"""
        return self._decorator("update", state)

    def _dispatch(
        self,
        phase: str,
        state: str,
        path: list[str],
        epoch: int,
        event: str | None,
        ticket: Ticket | None,
        dt: float,
        elapsed: float,
    ) -> list[str] | None:
        """按注册顺序执行当前阶段回调，汇总本次更新产生的事件"""
        handlers = self._handlers.get((phase, state))  # 只调用该状态和阶段的处理函数
        if not handlers:
            return None
        params = self._params[ticket].copy() if ticket is not None else {}  # 事件参数快照
        # 保存值快照并弱引用机器，允许调用方在回调结束后读取快照
        ctx = Context(state, path[1:], event, params, self.data, dt, elapsed, epoch, ref(self))
        events: list[str] = []  # 待核心按执行世代入队的事件
        self._active_context = ctx
        try:
            for handler, takes_context in handlers:
                result = handler(ctx) if takes_context else handler()  # 本次调用的返回值
                if (
                    inspect.isawaitable(result)
                    or inspect.isasyncgen(result)
                    or inspect.isgenerator(result)
                ):
                    if inspect.iscoroutine(result) or inspect.isgenerator(result):
                        result.close()
                    raise TypeError("Callbacks must be synchronous non-generator functions")
                if phase == "update" and result is not None:
                    events.append(event_name(result))
        finally:
            self._active_context = None  # 回调抛错时也撤销快照的投递权限
        return events or None

    def _ticket(self, params: dict[str, Any]) -> Ticket | None:
        """只有带参数的事件才需要分配参数索引"""
        if not params:
            return None
        ticket = Ticket()  # 由当前事件独占的参数索引
        self._params[ticket] = params
        return ticket

    @contextmanager
    def _driving(self) -> Iterator[None]:
        """进入原生驱动前拒绝重入，回调内仍可投递事件"""
        if not self._driver.acquire(blocking=False):
            raise RuntimeError("Machine is already being driven, use post() in callbacks")
        try:
            yield
        finally:
            self._driver.release()

    def _started(self) -> Engine:
        """在普通函数中懒启动，避免生成器将回调抛出的 StopIteration 改写"""
        if self._engine is None:
            self._engine = self._definition.build(self._capacity)  # 只在首次启动时构建
        if not self._engine.running:
            self._engine.drive("start", self._dispatch)
        return self._engine

    def start(self) -> None:
        """显式进入初始状态，重复调用时保留当前活跃路径"""
        with self._driving():
            self._started()

    def stop(self) -> None:
        """退出活跃状态并丢弃待处理事件，保留配置的历史记录"""
        with self._driving():
            if self._engine is not None and self._engine.running:
                self._engine.drive("stop", self._dispatch)

    def reset(self) -> None:
        """停止并清除历史记录，下次启动时从初始状态开始"""
        with self._driving():
            if self._engine is not None:
                self._engine.drive("reset", self._dispatch)

    def post(self, event: str, /, **params: Any) -> None:
        """按需启动并仅入队，可从运行中的回调或其他线程调用"""
        event_name(event)
        if self._engine is not None and self._engine.running:
            self._engine.post(event, self._ticket(params))
        else:
            if self._driver.locked():
                raise RuntimeError("Cannot post events while the machine is starting or stopping")
            with self._driving():
                self._started().post(event, self._ticket(params))

    def send(self, event: str, /, **params: Any) -> str | None:
        """同步投递并处理一批事件，返回处理完成后的叶子状态"""
        event_name(event)
        with self._driving():
            engine = self._started()  # 保证投递和处理发生在同一次驱动中
            engine.post(event, self._ticket(params))
            engine.drive("process", self._dispatch)
            return self.state

    def process_events(self) -> str | None:
        """在不执行周期更新的情况下处理至多一批排队事件"""
        with self._driving():
            self._started().drive("process", self._dispatch)
            return self.state

    def tick(self) -> str | None:
        """执行一次核心周期，先处理队列，再从父到子更新并处理结果"""
        with self._driving():
            self._started().drive("tick", self._dispatch)
            return self.state

    def _switch(self, target: str, force: bool, params: dict[str, Any]) -> str | None:
        """提交直接切换命令并驱动核心处理当前批次"""
        self._definition.check_target(target)
        with self._driving():
            engine = self._started()  # 保证切换命令及其处理共享一次驱动
            engine.switch_task(target, force, self._ticket(params))
            engine.drive("process", self._dispatch)
            return self.state

    def switch(self, target: str, /, **params: Any) -> str | None:
        """通过协作抢占切换至已声明状态，无需额外注册转移"""
        return self._switch(target, False, params)

    def force(self, target: str, /, **params: Any) -> str | None:
        """通过最高优先级的强制抢占切换至已声明状态"""
        return self._switch(target, True, params)

    def graph(self, format: str = "mermaid") -> str:
        """导出 Mermaid 或 DOT 状态图，首次启动前预览不会冻结声明"""
        engine = self._engine or self._definition.build(self._capacity)  # 临时或运行中引擎
        return engine.graph(format)
