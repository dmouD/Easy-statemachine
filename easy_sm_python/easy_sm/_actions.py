"""按状态执行可取消的后台动作，在驱动线程按进入编号结算结果"""

from __future__ import annotations

import inspect
from collections.abc import Awaitable, Callable, Mapping
from dataclasses import dataclass, field
from threading import Event, Lock
from time import monotonic
from types import MappingProxyType
from typing import TYPE_CHECKING, Any, TypeVar
from weakref import ref

from ._definition import event_name
from ._validation import finite_number
from ._validation import takes_context as _takes_context

if TYPE_CHECKING:
    from asyncio import Future as AsyncFuture
    from concurrent.futures import Future, ThreadPoolExecutor

    from ._machine import Context, Machine

# 装饰器返回原函数，保留参数类型和异步函数身份
Handler = TypeVar("Handler", bound=Callable[..., Any])


@dataclass(frozen=True, slots=True)
class ActionContext:
    """单次尝试的工作线程快照，参数只读，参数值仍与调用方共享"""

    state: str  # 执行动作的完整状态名
    event: str | None  # 触发进入状态的事件
    params: Mapping[str, Any]  # 进入参数的只读浅拷贝
    epoch: int  # 本次进入编号，重试时沿用
    attempt: int  # 从一开始的尝试次数
    cancel_event: Event = field(repr=False)  # 同步任务可在等待期间响应取消

    @property
    def cancelled(self) -> bool:
        """判断是否因退出、停机或超时而请求取消"""
        return self.cancel_event.is_set()


@dataclass(frozen=True, slots=True)
class ActionResult:
    """最后一次尝试的结算快照，进入同一状态时清除旧记录"""

    state: str  # 归属的完整状态名
    epoch: int  # 发生本次结算的进入编号
    attempt: int  # 最后一次尝试的序号
    value: Any = None  # 动作正常返回的业务结果
    error: BaseException | None = None  # 失败时保留原始异常

    @property
    def ok(self) -> bool:
        """区分正常返回和执行失败，包括成功返回空值的情况"""
        return self.error is None

    @property
    def timed_out(self) -> bool:
        """判断本次失败是否属于超时"""
        return isinstance(self.error, TimeoutError)


def _seconds(value: float, name: str, *, allow_zero: bool = False) -> float:
    """拒绝布尔值、非有限秒数和超出约定范围的时长"""
    seconds = finite_number(value, name)  # 统一用于单调时钟计算
    if seconds < 0 or (not allow_zero and not seconds):
        raise ValueError(f"Invalid {name}: {value!r}")
    return seconds


@dataclass(slots=True)
class Attempt:
    """一个工作任务只持有自己的上下文和协程句柄，不持有状态机"""

    ctx: ActionContext  # 每次尝试各有独立取消信号
    ready_at: float  # 重试间隔结束时允许调度的单调时刻
    deadline: float | None = None  # 本次调度后的截止时刻，包含等待工作槽的时间
    future: Future[tuple[float, ActionResult]] | None = None  # 后台任务返回的时间和结果
    task: AsyncFuture[Any] | None = None  # 协程运行时由工作线程设置

    def cancel(self) -> None:
        """请求同步任务协作退出，同时唤醒正在等待的协程"""
        self.ctx.cancel_event.set()
        task = self.task  # 持有局部引用，允许工作线程同时清除句柄
        if task is not None:
            try:
                task.get_loop().call_soon_threadsafe(task.cancel)
            except RuntimeError:
                pass  # 协程刚好完成时事件循环可能已经关闭

    async def wait(self, awaitable: Awaitable[Any]) -> Any:
        """在工作线程的独立事件循环中运行协程，处理提交与取消间的竞态"""
        import asyncio

        self.task = asyncio.ensure_future(awaitable)
        try:
            if self.ctx.cancelled:
                self.task.cancel()
            return await self.task
        finally:
            self.task = None  # 及时释放循环和协程引用

    def execute(
        self, handler: Callable[..., Any], takes_context: bool
    ) -> tuple[float, ActionResult]:
        """记录完成时间，防止主循环偶尔延迟检查而误判已按时完成的动作"""
        from concurrent.futures import Future

        ctx = self.ctx  # 本次工作线程快照
        try:
            if ctx.cancelled:
                raise RuntimeError("Action cancelled before starting")
            value = handler(ctx) if takes_context else handler()  # 本次动作的返回值
            if inspect.isawaitable(value) and not isinstance(value, Future):
                import asyncio

                value = asyncio.run(self.wait(value))  # 协程与调用方事件循环隔离
            if isinstance(value, Future) or inspect.isawaitable(value):
                if inspect.iscoroutine(value):
                    value.close()
                raise TypeError(
                    "An action must resolve its Future or nested awaitable before returning"
                )
            if inspect.isgenerator(value) or inspect.isasyncgen(value):
                if inspect.isgenerator(value):
                    value.close()
                raise TypeError("An action must not return a generator")
        except BaseException as error:
            if not isinstance(error, Exception):
                from asyncio import CancelledError

                if not isinstance(error, CancelledError):
                    raise  # 控制流异常交给驱动线程原样抛出
            return monotonic(), ActionResult(ctx.state, ctx.epoch, ctx.attempt, error=error)
        return monotonic(), ActionResult(ctx.state, ctx.epoch, ctx.attempt, value=value)


class ActionPool:
    """按需创建工作池，提交前限制总任务数，并保证同一状态的动作不会重叠"""

    def __init__(self, machine: Machine) -> None:
        """未使用动作的机器不会创建线程"""
        self._capacity = 4  # 包含未响应取消的旧任务，避免重启后无限增加工作量
        active: dict[str, Attempt] = {}  # 工作线程仍在执行的任务
        lock = Lock()  # 只保护驱动线程和完成回调共享的工作槽
        pool = ref(self)  # 外部保留带异常栈的结果时，工作池仍能随机器停止

        def cancel_pending(_: object) -> None:
            """机器被回收时通知仍在后台运行的任务，避免在工作线程调用用户退出钩子"""
            with lock:
                pending = tuple(active.values())  # 复制快照后再唤醒工作线程
            for job in pending:
                job.cancel()
            remaining = pool()  # 及时结束已空闲的工作线程
            if remaining is not None:
                remaining.close()

        self._owner = ref(machine, cancel_pending)  # 让回收通知不依赖用户保留状态机
        self._busy = active  # 同一状态被取消后仍需等待旧的物理动作结束
        self._lock = lock  # 回收通知只捕获工作槽和锁，不持有机器或线程池
        self._pool: ThreadPoolExecutor | None = None  # 正在使用的惰性线程池

    def submit(self, job: Attempt, handler: Callable[..., Any], takes_context: bool) -> None:
        """槽位不足时留待后续周期再试，禁止无限堆积待执行任务"""
        state = job.ctx.state  # 只在完成回调内保留状态名，不保留业务对象
        with self._lock:
            if state in self._busy or len(self._busy) >= self._capacity:
                return
            self._busy[state] = job

        pool_ref = ref(self)  # 结果中的异常栈可能保留 Future，完成回调不能长期占用工作池

        def release(_: Future[Any] | None, _watch: object = self._owner) -> None:
            """保留机器回收通知到工作结束，工作池仍在时释放本次的执行槽"""
            pool = pool_ref()  # 仅在工作完成时临时持有工作池
            if pool is not None:
                with pool._lock:
                    pool._busy.pop(state, None)

        try:
            if self._pool is None:
                from concurrent.futures import ThreadPoolExecutor

                self._pool = ThreadPoolExecutor(self._capacity, thread_name_prefix="easy-sm")
            job.future = self._pool.submit(job.execute, handler, takes_context)
        except BaseException:
            release(None)
            raise
        job.future.add_done_callback(release)

    def close(self) -> None:
        """不阻塞驱动线程，保留尚未退出的工作槽供下次启动时检查"""
        if self._pool is not None:
            self._pool.shutdown(wait=False, cancel_futures=True)
            self._pool = None  # 下次启动时按需重新创建


@dataclass(slots=True)
class Action:
    """绑定到一个状态的重试策略和执行进度，由驱动线程独占"""

    pool: ActionPool  # 本机所有动作共享的有限工作槽
    handler: Callable[..., Any]  # 在后台执行的业务函数
    takes_context: bool  # 是否传入动作上下文
    success: str  # 正常完成时的事件
    failure: str  # 重试用尽时的事件
    timeout: float | None  # 每次尝试的超时秒数
    retries: int  # 首次执行之外允许重试的次数
    retry_delay: float  # 失败后再次调度前的等待秒数
    current: Attempt | None = None  # 当前有效的尝试，退出后立即断开
    result: ActionResult | None = None  # 只保存最终结算结果

    def prepare(self, ctx: Context) -> None:
        """在用户进入钩子前清除旧结果，并复制本轮原始参数"""
        self.result = None  # 重入不能读到上一次的成功结果
        params = MappingProxyType(ctx.params.copy())  # 防止后台更新参数表
        first = ActionContext(ctx.state, ctx.event, params, ctx.epoch, 1, Event())  # 首次执行
        self.current = Attempt(first, 0.0)  # 进入钩子全部完成后再启动计时

    def launch(self) -> None:
        """同一状态的用户进入钩子全部成功后，才允许提交工作任务"""
        if self.current is None:
            return
        self.current.ready_at = monotonic()
        self._submit(self.current, self.current.ready_at)

    def _submit(self, job: Attempt, now: float) -> None:
        """第一次调度时才开始计时，重试间隔不占用执行时间"""
        if self.timeout is not None and job.deadline is None:
            job.deadline = now + self.timeout
        self.pool.submit(job, self.handler, self.takes_context)

    def exit(self) -> None:
        """断开旧结果，迟到的任务完成后只能释放工作槽"""
        if self.current is not None:
            self.current.cancel()
            self.current = None

    def update(self, ctx: Context) -> str | None:
        """只在驱动周期检查完成、超时和重试，最终事件再由核心校验进入编号"""
        job = self.current  # 一次检查只处理一个尝试
        if job is None or job.ctx.epoch != ctx.epoch:
            return None
        now = monotonic()  # 同一周期内的调度和判时使用同一时刻
        if now < job.ready_at:
            return None
        finished = now  # 已完成任务采用工作线程记录的时刻
        outcome = None  # 本轮尚未产生结果
        if job.future is not None and job.future.done():
            finished, outcome = job.future.result()
        if job.deadline is not None and finished >= job.deadline:
            job.cancel()
            error = TimeoutError(f"Action {ctx.state!r} timed out on attempt {job.ctx.attempt}")
            outcome = ActionResult(ctx.state, ctx.epoch, job.ctx.attempt, error=error)
        if outcome is None:
            if job.future is None:
                self._submit(job, now)
            return None
        if not outcome.ok and job.ctx.attempt <= self.retries:
            previous = job.ctx  # 保留进入参数和编号，取消信号独立
            retry = ActionContext(
                previous.state,
                previous.event,
                previous.params,
                previous.epoch,
                previous.attempt + 1,
                Event(),
            )
            self.current = Attempt(retry, now + self.retry_delay)
            if not self.retry_delay:
                self._submit(self.current, now)
            return None
        self.current = None  # 即使没有匹配转移也不重复投递
        self.result = outcome
        return self.success if outcome.ok else self.failure


class Actions:
    """独立的动作和计时注册表，按需挂入现有生命周期"""

    def __init__(self) -> None:
        """没有异步动作的机器不需要工作池"""
        self._pool: ActionPool | None = None  # 首次注册动作时分配
        self._actions: dict[str, Action] = {}  # 每个状态至多一个后台动作
        self._timeouts: set[tuple[str, str]] = set()  # 防止同一状态重复注册相同计时事件

    def action(
        self,
        machine: Machine,
        state: str,
        *,
        success: str,
        failure: str,
        timeout: float | None,
        retries: int,
        retry_delay: float,
    ) -> Callable[[Handler], Handler]:
        """生成一次异步动作注册器，保留用户函数本身"""
        event_name(success)
        event_name(failure)
        if type(retries) is not int:
            raise TypeError("retries must be an integer")
        if retries < 0:
            raise ValueError("retries must be a non-negative integer")
        duration = None if timeout is None else _seconds(timeout, "timeout")  # 尝试时限
        delay = _seconds(retry_delay, "retry_delay", allow_zero=True)  # 重试间隔
        owner = ref(machine)  # 保存未使用的装饰器不会延长状态机寿命
        registry = ref(self)  # 外部保留装饰器也不延长动作注册表和线程池的寿命

        def register(handler: Handler) -> Handler:
            """仅登记动作声明，全部用户回调注册完成后再统一绑定"""
            sm = owner()  # 临时持有声明所属机器
            actions = registry()  # 只在注册过程中持有本机动作表
            if sm is None or actions is None:
                raise RuntimeError("The machine no longer exists")
            sm._check_editable()
            if state in actions._actions:
                raise ValueError(f"Duplicate action for {state!r}")
            takes_context = _takes_context(handler, action=True)  # 在线程启动前验证回调
            sm._definition.add_state(state)
            if actions._pool is None:
                actions._pool = ActionPool(sm)
            actions._actions[state] = Action(
                actions._pool, handler, takes_context, success, failure, duration, retries, delay
            )
            return handler

        return register

    def bind(self, handlers: dict[tuple[str, str], list[tuple[Callable[..., Any], bool]]]) -> None:
        """把动作放到用户钩子两侧，声明顺序不影响启动和取消时机"""
        for state, action in self._actions.items():
            entering = handlers.setdefault(("enter", state), [])  # 在进入前后分别准备和提交
            entering.insert(0, (action.prepare, True))
            entering.append((action.launch, False))
            handlers.setdefault(("update", state), []).append((action.update, True))
            handlers.setdefault(("exit", state), []).insert(0, (action.exit, False))

    def timeout(self, machine: Machine, state: str, seconds: float, event: str) -> None:
        """按状态驻留时间超时，每次进入最多为同一事件投递一次"""
        machine._check_editable()
        duration = _seconds(seconds, "seconds")  # 超时阈值
        key = (state, event_name(event))  # 不同时间点可配置不同事件
        if key in self._timeouts:
            raise ValueError(f"Duplicate timeout for {state!r}, {event!r}")
        fired: int | None = None  # 最近一次投递所属的进入编号

        @machine.update(state)
        def check(ctx: Context) -> str | None:
            """复用核心的单调驻留时间和更新结果隔离机制"""
            nonlocal fired
            if fired != ctx.epoch and ctx.elapsed >= duration:
                fired = ctx.epoch
                return event
            return None

        self._timeouts.add(key)

    def result(self, state: str) -> ActionResult | None:
        """查询最近结算的结果，正在执行或尚未进入时为空"""
        action = self._actions.get(state)  # 按完整状态名查询
        return action.result if action is not None else None

    def close(self) -> None:
        """显式停机和异常停机统一取消任务，覆盖未触发退出回调的路径"""
        if self._pool is not None:
            for action in self._actions.values():
                action.exit()
            self._pool.close()
