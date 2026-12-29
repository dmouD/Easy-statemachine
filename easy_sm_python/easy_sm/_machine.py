"""易用的状态机入口、生命周期装饰器和回调上下文"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from threading import Lock
from typing import Any, TypeVar
from weakref import ReferenceType, WeakKeyDictionary, ref

from ._actions import ActionResult, Actions
from ._definition import Definition, Transitions, event_name
from ._monitor import Monitor, Status, Transition, save_trace
from ._native import Engine
from ._validation import check_synchronous
from ._validation import takes_context as _takes_context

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


class Machine:
    """以初始状态和可选的转移表定义状态机，首次驱动时启动 C++ 核心"""

    def __init__(
        self,
        initial: str,
        transitions: Transitions | None = None,
        *,
        max_queue_size: int = 256,
        trace_capacity: int = 0,
    ):
        """准备声明及共享数据，在首次启动前允许继续注册转移和装饰器"""
        if type(max_queue_size) is not int or max_queue_size < 1:
            raise ValueError("max_queue_size must be a positive integer")
        if type(trace_capacity) is not int or trace_capacity < 0:
            raise ValueError("trace_capacity must be a non-negative integer")
        self.data: dict[str, Any] = {}  # 所有回调共享，停止和重置时保留
        self._definition = Definition(initial, transitions)  # 尚未运行的状态图
        self._capacity = max_queue_size  # 原生事件队列容量
        self._engine: Engine | None = None  # 首次驱动时创建的核心引擎
        self._driver = Lock()  # 防止并发或递归进入核心生命周期
        self._owner = ref(self)  # 为各次回调复用同一个弱引用
        self._active_context: Context | None = None  # 仅当回调执行时允许通过该快照发事件
        self._monitor = Monitor(trace_capacity) if trace_capacity else None  # 可选转移观测
        self._actions: Actions | None = None  # 有动作或计时需求时再创建注册表
        self._guards: list[tuple[Callable[..., bool], bool]] = []  # 守卫函数与参数形式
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
        return (self._engine.state or None) if self._engine is not None else None

    def status(self) -> Status:
        """读取活跃路径、叶子驻留时间和候选事件，不启动机器或调用守卫"""
        if self._engine is None:
            return Status(False, (), 0.0, ())
        running, path, elapsed, events = self._engine.status()  # 同一时刻的核心快照
        return Status(running, tuple(path[1:]), elapsed, tuple(events))

    @property
    def trace(self) -> tuple[Transition, ...]:
        """取出保留的转移记录快照，默认不保存任何记录"""
        return tuple(self._monitor.records) if self._monitor is not None else ()

    def save_trace(self, path: str | Path) -> None:
        """将当前有界缓冲区中的转移写入 JSON Lines 文件"""
        save_trace(path, self.trace)

    def observe(self, handler: Handler) -> Handler:
        """注册同步观测函数，按顺序接收每次核心转移或拒绝的记录"""
        self._check_editable()
        if not _takes_context(handler):
            raise TypeError("An observer must accept one transition")
        if self._monitor is None:
            self._monitor = Monitor(0)
        self._monitor.listeners.append(handler)
        return handler

    def _check_editable(self) -> None:
        """在构建后拒绝无法同步到原生引擎的新声明"""
        if self._engine is not None or self._driver.locked():
            raise RuntimeError("Register states, transitions and callbacks before starting")

    def on(
        self,
        source: str,
        event: str,
        target: str,
        *,
        guard: Callable[..., bool] | None = None,
    ) -> Machine:
        """同组守卫按注册顺序求值，首个通过的规则生效，无条件规则放在最后"""
        self._check_editable()
        if guard is None:
            self._definition.on(source, event, target)
        else:
            takes_context = _takes_context(guard)  # 先校验，避免无效条件占用索引
            self._definition.on(source, event, target, len(self._guards))
            self._guards.append((guard, takes_context))
        return self

    def action(
        self,
        state: str,
        *,
        success: str = "done",
        failure: str = "failed",
        timeout: float | None = None,
        retries: int = 0,
        retry_delay: float = 0.0,
    ) -> Callable[[Handler], Handler]:
        """进入状态时在后台执行动作，由 tick 收取结果并按需重试"""
        self._check_editable()
        if self._actions is None:
            self._actions = Actions()
        return self._actions.action(
            self,
            state,
            success=success,
            failure=failure,
            timeout=timeout,
            retries=retries,
            retry_delay=retry_delay,
        )

    def action_result(self, state: str) -> ActionResult | None:
        """读取该状态最近一次动作的最终结果，尚未结算时返回空值"""
        return self._actions.result(state) if self._actions is not None else None

    def timeout(self, state: str, seconds: float, event: str = "timeout") -> Machine:
        """为状态添加在本次进入期间只触发一次的超时事件"""
        self._check_editable()
        if self._actions is None:
            self._actions = Actions()
        self._actions.timeout(self, state, seconds, event)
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
        phase: str | int,
        state: str,
        path: list[str],
        epoch: int,
        event: str | None,
        ticket: Ticket | None,
        dt: float,
        elapsed: float,
    ) -> list[str] | bool | None:
        """执行单条条件判断或一个阶段的回调，原生层已过滤无回调的阶段"""
        # 普通生命周期可能绑定多个回调，单条守卫只求值一次
        handlers = (
            (self._guards[phase],) if isinstance(phase, int) else self._handlers[phase, state]
        )
        ctx = None  # 仅首次遇到有参回调时构造快照
        events: list[str] | None = None  # 有更新事件时才分配列表
        try:
            for handler, takes_context in handlers:
                if takes_context and ctx is None:
                    # 同一阶段的多个回调共享一份独立的事件参数快照
                    params = self._params[ticket].copy() if ticket is not None else {}
                    ctx = Context(
                        state, path[1:], event, params, self.data, dt, elapsed, epoch, self._owner
                    )
                    self._active_context = ctx
                result: Any = handler(ctx) if takes_context else handler()  # 本次调用的返回值
                if isinstance(phase, int):
                    if type(result) is not bool:
                        check_synchronous(result)
                        raise TypeError("A guard must return bool")
                    return result
                if result is None:
                    continue
                if type(result) is not str:
                    check_synchronous(result)
                if phase == "update":
                    if events is None:
                        events = []
                    events.append(event_name(result))
        finally:
            self._active_context = None  # 回调抛错时也撤销快照的投递权限
        return events

    def _ticket(self, params: dict[str, Any] | None) -> Ticket | None:
        """只有带参数的事件才需要分配参数索引"""
        if not params:
            return None
        ticket = Ticket()  # 由当前事件独占的参数索引
        self._params[ticket] = params
        return ticket

    def _build(self) -> Engine:
        """固定回调位图，避免无回调的状态在每次更新时构造 Python 上下文"""
        handlers = self._handlers  # 无后台动作时直接复用登记表
        if self._actions is not None:
            handlers = {key: values.copy() for key, values in handlers.items()}
            self._actions.bind(handlers)
        masks: dict[str, int] = {}  # 与原生层的进入、更新、退出三个位值一致
        bits = {"enter": 1, "update": 2, "exit": 4}  # 按阶段选择回调位
        for phase, state in handlers:
            masks[state] = masks.get(state, 0) | bits[phase]
        limit = self._monitor.limit if self._monitor is not None else 0  # 原生记录保留量
        engine = self._definition.build(self._capacity, masks, limit)  # 构建成功后才固定声明
        self._handlers = handlers
        return engine

    def _drive(
        self, operation: str, name: str = "", params: dict[str, Any] | None = None
    ) -> str | None:
        """驱动全程只占用一次非阻塞锁，保持按需启动、投递和消费的顺序"""
        if not self._driver.acquire(False):
            raise RuntimeError("Machine is already being driven, use post() in callbacks")
        engine = self._engine  # 本次操作始终使用同一台原生引擎
        try:
            if operation in ("stop", "reset"):
                if engine is not None and (operation == "reset" or engine.running):
                    engine.drive(operation, self._dispatch)
                return None
            if engine is None:
                self._engine = engine = self._build()
            if not engine.running:
                engine.drive("start", self._dispatch)
            if operation == "start":
                return None
            if operation in ("send", "post"):
                engine.post(name, self._ticket(params))
                if operation == "post":
                    return None
                operation = "process"
            elif operation in ("switch", "force"):
                engine.switch_task(name, operation == "force", self._ticket(params))
                operation = "process"
            return engine.drive(operation, self._dispatch) or None
        finally:
            try:
                # 异常停机可能跳过退出回调，仍要发出动作取消信号
                if self._actions is not None and engine is not None and not engine.running:
                    self._actions.close()
                if self._monitor is not None and engine is not None:
                    self._monitor.collect(engine)
            finally:
                self._driver.release()

    def start(self) -> None:
        """显式进入初始状态，重复调用时保留当前活跃路径"""
        self._drive("start")

    def stop(self) -> None:
        """退出活跃状态并丢弃待处理事件，保留配置的历史记录"""
        self._drive("stop")

    def reset(self) -> None:
        """停止并清除历史记录，下次启动时从初始状态开始"""
        self._drive("reset")

    def post(self, event: str, /, **params: Any) -> None:
        """按需启动并仅入队，可从运行中的回调或其他线程调用"""
        event_name(event)
        if self._engine is not None and self._engine.running:
            self._engine.post(event, self._ticket(params))
        else:
            if self._driver.locked():
                raise RuntimeError("Cannot post events while the machine is starting or stopping")
            self._drive("post", event, params)

    def send(self, event: str, /, **params: Any) -> str | None:
        """同步投递并处理一批事件，返回处理完成后的叶子状态"""
        event_name(event)
        return self._drive("send", event, params)

    def process_events(self) -> str | None:
        """在不执行周期更新的情况下处理至多一批排队事件"""
        return self._drive("process")

    def tick(self) -> str | None:
        """执行一次核心周期，先处理队列，再从父到子更新并处理结果"""
        return self._drive("tick")

    def switch(self, target: str, /, **params: Any) -> str | None:
        """通过协作抢占切换至已声明状态，无需额外注册转移"""
        self._definition.check_target(target)
        return self._drive("switch", target, params)

    def force(self, target: str, /, **params: Any) -> str | None:
        """通过最高优先级的强制抢占切换至已声明状态"""
        self._definition.check_target(target)
        return self._drive("force", target, params)

    def graph(self, format: str = "mermaid") -> str:
        """导出 Mermaid 或 DOT 状态图，首次启动前预览不会冻结声明"""
        # 预览不执行任何回调，也不绑定或提交后台动作
        engine = self._engine or self._definition.build(self._capacity, {}, 0)
        return engine.graph(format)
