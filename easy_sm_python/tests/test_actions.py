"""验证后台动作、异步取消、超时、重试和有限执行槽"""

import asyncio
import gc
import inspect
import time
import weakref
from concurrent.futures import Future
from threading import Event, current_thread

import pytest

from easy_sm import ActionContext, ActionResult, Machine, _actions


def _drive_until(sm, expected):
    """允许线程调度交错，始终限制测试最长等待时间"""
    deadline = time.monotonic() + 5  # 卡住时显示最终活跃路径
    while sm.tick() != expected:
        assert time.monotonic() < deadline, sm.path
        time.sleep(0.001)


@pytest.fixture
def attempts(monkeypatch):
    """观察提交的工作句柄，让测试能控制完成时刻与驱动检查时刻的先后"""
    submitted = []  # 只记录真正得到执行槽的尝试
    original = _actions.ActionPool.submit  # 保留真实线程池和取消路径

    def capture(pool, job, handler, takes_context):
        """记录工作句柄，不改变任何调度条件"""
        original(pool, job, handler, takes_context)
        if job.future is not None:
            submitted.append(job.future)

    monkeypatch.setattr(_actions.ActionPool, "submit", capture)
    return submitted


def test_nonblocking_action_and_result():
    """工作线程拿到进入快照，主线程继续驱动，正常返回假值也表示成功"""
    sm = Machine("idle", {"idle": {"go": "work"}, "work": {"done": "end"}})  # 动作流程
    started = Event()  # 工作线程已开始等待
    finish = Event()  # 由主线程控制完成时刻
    driver = current_thread()  # 业务回调和动作执行的线程应不同
    inputs = []  # 观察工作线程得到的进入参数
    outputs = []  # 进入下一状态时应能查询动作结果
    payload = object()  # 验证浅拷贝保留对象身份

    @sm.action("work")
    def compute(ctx):
        """等到驱动线程放行后返回一个有意义的假值"""
        inputs.append(ctx)
        started.set()
        assert current_thread() is not driver
        assert finish.wait(timeout=5)
        return False

    @sm.enter("end")
    def record():
        """在驱动线程消费已结算的结果"""
        assert current_thread() is driver
        outputs.append(sm.action_result("work"))

    try:
        assert compute.__name__ == "compute"
        assert sm.action_result("work") is None
        assert sm.send("go", detail=payload) == "work"
        assert started.wait(timeout=5)
        ctx = inputs[0]  # 动作只能读取进入时复制的参数
        assert isinstance(ctx, ActionContext) and not ctx.cancelled
        assert ctx.state == "work" and ctx.event == "go" and ctx.attempt == 1
        assert ctx.params["detail"] is payload
        with pytest.raises(TypeError):
            ctx.params["detail"] = "changed"
        assert sm.tick() == "work" and sm.action_result("work") is None
        finish.set()
        _drive_until(sm, "end")
        result = sm.action_result("work")  # 终态保留本轮完成记录
        assert isinstance(result, ActionResult) and outputs == [result]
        assert result.state == "work" and result.epoch == ctx.epoch
        assert result.ok and not result.timed_out and result.value is False
        assert result.attempt == 1 and result.error is None
    finally:
        finish.set()
        sm.stop()


def test_coroutine_success_in_existing_event_loop():
    """驱动线程已有事件循环时，零参数动作仍能异步等待并返回结果"""
    sm = Machine("a", {"a": {"ok": "b"}})  # 使用自定义成功事件

    @sm.action("a", success="ok")
    async def fetch():
        """在后台事件循环完成一次真正的挂起和恢复"""
        await asyncio.sleep(0)
        return 42

    async def run():
        """模拟应用的异步主循环"""
        deadline = time.monotonic() + 5  # 避免失败时无限挂起
        while sm.tick() != "b":
            assert time.monotonic() < deadline, sm.state
            await asyncio.sleep(0.001)

    try:
        asyncio.run(run())
        assert sm.action_result("a").value == 42
    finally:
        sm.stop()


def test_coroutine_cancelled_on_exit():
    """退出状态及时唤醒正在等待的协程，不要求用户轮询取消标志"""
    sm = Machine("work", {"work": {"abort": "idle"}})  # 中断后不再处理动作结果
    waiting = Event()  # 确认协程已经开始运行
    ended = Event()  # 确认协程执行清理代码

    @sm.action("work")
    async def wait(ctx):
        """在取消时检查上下文中的协作取消信号"""
        waiting.set()
        try:
            await asyncio.sleep(5)
        except asyncio.CancelledError:
            if ctx.cancelled:
                ended.set()
            raise

    try:
        sm.start()
        assert waiting.wait(timeout=5)
        assert sm.send("abort") == "idle"
        assert ended.wait(timeout=3)
        assert sm.tick() == "idle" and sm.action_result("work") is None
    finally:
        sm.stop()


@pytest.mark.parametrize("operation", ["stop", "reset", "force", "exception"])
def test_cancel_even_if_exit_callback_skipped(operation):
    """停机、重置和强制切换都通知任务，异常跳过后续退出回调时仍要清理"""
    sm = Machine("a", {"a": {"go": "b"}})  # 退出前执行用户自定义钩子
    started = Event()  # 工作线程已收到取消信号句柄
    cancelled = Event()  # 记录工作线程已响应取消

    @sm.exit("a")
    def leave():
        """在动作退出处理之前抛错，验证停机兜底"""
        if operation == "exception":
            raise ValueError("exit failed")

    @sm.action("a")
    def block(ctx):
        """不访问状态机，只等待取消信号"""
        started.set()
        if ctx.cancel_event.wait(timeout=5):
            cancelled.set()

    sm.start()
    assert started.wait(timeout=5)
    if operation == "exception":
        with pytest.raises(ValueError, match="exit failed"):
            sm.send("go")
        assert not sm.running
    elif operation == "force":
        assert sm.force("b") == "b"
    else:
        getattr(sm, operation)()
        assert not sm.running
    assert cancelled.wait(timeout=3)
    assert sm.action_result("a") is None
    sm.stop()


@pytest.mark.parametrize("operation", ["stop", "reset", "force"])
def test_reentry_waits_for_old_work_and_ignores_late_result(attempts, operation):
    """同名状态重新启动也不能与尚未真正退出的旧动作并行"""
    sm = Machine("a", {"a": {"done": "b"}})  # 同名重入时进入编号不同
    released = Event()  # 模拟同步接口暂时不响应取消
    started = Event()  # 等待旧任务开始
    contexts = []  # 每次执行快照及其进入编号

    @sm.action("a")
    def perform(ctx):
        """旧任务迟到的成功结果不应进入新一轮"""
        contexts.append(ctx)
        if len(contexts) == 1:
            started.set()
            assert released.wait(timeout=5)
            return "old"
        return "new"

    try:
        sm.start()
        assert started.wait(timeout=5)
        if operation == "force":
            sm.force("a")
        else:
            getattr(sm, operation)()
            sm.start()
        assert contexts[0].cancelled
        for _ in range(8):
            assert sm.tick() == "a"
        assert len(attempts) == 1
        released.set()
        _drive_until(sm, "b")
        assert len(contexts) == 2 and contexts[0].epoch != contexts[1].epoch
        assert sm.action_result("a").value == "new"
        assert sm.action_result("a").epoch == contexts[1].epoch
        assert sm.force("a") == "a" and sm.action_result("a") is None
    finally:
        released.set()
        sm.stop()


def test_retry_delay_and_original_error(monkeypatch, attempts):
    """用可控时钟验证重试时刻、最大尝试次数和最终异常身份"""
    now = 0.0  # 每次推进由测试显式指定
    monkeypatch.setattr(_actions, "monotonic", lambda: now)
    sm = Machine("a", {"a": {"give_up": "b"}})  # 连续失败后使用自定义事件
    errors = [ValueError(str(i)) for i in range(3)]  # 每次产生不同的原始异常
    contexts = []  # 检查重试保留同一轮的进入信息

    @sm.action("a", failure="give_up", retries=2, retry_delay=2)
    def fail(ctx):
        """每次尝试都失败，最后一次错误供策略查询"""
        contexts.append(ctx)
        raise errors[ctx.attempt - 1]

    try:
        sm.start()
        for index in (0, 1):
            attempts[index].result(timeout=5)
            assert sm.tick() == "a" and sm.action_result("a") is None
            now += 1.99  # 尚未达到重试间隔
            assert sm.tick() == "a" and len(attempts) == index + 1
            now = (index + 1) * 2.0  # 正好达到重试时刻
            _wait_for_submission(sm, attempts, index + 2)
        attempts[2].result(timeout=5)
        assert sm.tick() == "b"
        result = sm.action_result("a")  # 最后一次失败是唯一对外可见的结果
        assert result.error is errors[-1] and not result.ok and not result.timed_out
        assert result.attempt == 3 and [ctx.attempt for ctx in contexts] == [1, 2, 3]
        assert len({ctx.epoch for ctx in contexts}) == 1
    finally:
        sm.stop()


def _wait_for_submission(sm, attempts, count):
    """等待上次作业完成回调释放工作槽，不依赖线程调度顺序"""
    deadline = time.monotonic() + 5  # 异常调度的测试上限
    while len(attempts) < count:
        sm.tick()
        assert time.monotonic() < deadline
        time.sleep(0.001)


def test_finished_before_deadline_wins_even_if_tick_is_delayed(monkeypatch, attempts):
    """超时按实际工作完成时间判断，主循环忙不会抹掉已完成的结果"""
    now = 0.0  # 主线程和工作线程使用同一时钟
    monkeypatch.setattr(_actions, "monotonic", lambda: now)
    sm = Machine("a", {"a": {"done": "b", "failed": "c"}})  # 结果和失败分别转移
    sm.action("a", timeout=1)(lambda: "arrived")
    try:
        sm.start()
        attempts[0].result(timeout=5)
        now = 2.0  # 工作线程已完成，驱动线程才检查
        assert sm.tick() == "b"
        assert sm.action_result("a").value == "arrived"
    finally:
        sm.stop()


def test_timeout_retry_never_overlaps_uncooperative_action(monkeypatch, attempts):
    """旧接口迟迟未返回时，重试等待也受超时约束，不派发重复物理动作"""
    now = 0.0  # 可精确推进至每次尝试的截止时间
    monkeypatch.setattr(_actions, "monotonic", lambda: now)
    sm = Machine("a", {"a": {"done": "b", "failed": "c"}})  # 最终失败可转移
    started = Event()  # 旧调用已经进入阻塞操作
    release = Event()  # 由测试在超时后显式释放
    contexts = []  # 检查取消信号与实际发送的命令数量

    @sm.action("a", timeout=1, retries=1)
    def command(ctx):
        """模拟不支持提前取消的阻塞调用"""
        contexts.append(ctx)
        started.set()
        assert release.wait(timeout=5)

    try:
        sm.start()
        assert started.wait(timeout=5)
        now = 1.0  # 第一次超时，通知旧任务并安排重试
        assert sm.tick() == "a" and contexts[0].cancelled
        now = 2.0  # 第二次尝试等不到工作槽也会到期
        assert sm.tick() == "c" and len(attempts) == 1
        result = sm.action_result("a")  # 迟到的成功不能覆盖超时结果
        assert result.attempt == 2 and result.timed_out and isinstance(result.error, TimeoutError)
        release.set()
        attempts[0].result(timeout=5)
        assert sm.tick() == "c" and sm.action_result("a") is result
    finally:
        release.set()
        sm.stop()


def test_timed_out_attempt_can_retry_and_succeed(monkeypatch, attempts):
    """协作取消后，下一次尝试应复用进入快照并得到新的取消信号"""
    now = 0.0  # 测试只推进一次超时
    monkeypatch.setattr(_actions, "monotonic", lambda: now)
    sm = Machine("a", {"a": {"failed": "c"}})  # 第二次调用成功
    entered = Event()  # 第一次调用开始时通知驱动线程

    def completed(ctx):
        """守卫必须能读取本轮最终结果，不能得到旧任务的返回值"""
        result = sm.action_result("a")  # 已完成且属于当前进入编号的记录
        return result.epoch == ctx.epoch and result.value is True

    sm.on("a", "done", "b", guard=completed).on("a", "done", "c")

    @sm.action("a", timeout=1, retries=1)
    def run(ctx):
        """第一次需要取消，第二次直接完成"""
        if ctx.attempt == 1:
            entered.set()
            assert ctx.cancel_event.wait(timeout=5)
        return not ctx.cancelled

    try:
        sm.start()
        assert entered.wait(timeout=5)
        now = 1.0  # 到期后驱动线程请求取消
        assert sm.tick() == "a"
        _drive_until(sm, "b")
        assert len(attempts) == 2 and sm.action_result("a").value is True
    finally:
        sm.stop()


def test_state_timeout_rearms_and_requires_tick():
    """状态超时仅在周期更新中触发，重新进入后自动重新计时"""
    sm = Machine("a", {"a": {"expired": "b"}, "b": {"again": "a"}})  # 两轮计时
    assert sm.timeout("a", 0.000001, "expired") is sm
    assert sm.process_events() == "a"
    _drive_until(sm, "b")
    assert sm.send("again") == "a"
    _drive_until(sm, "b")
    sm.stop()


def test_timeout_rejected_by_guard_fires_only_once():
    """计时事件被条件拒绝后不在每次更新时重复投递"""
    sm = Machine("a")  # 超时事件始终被守卫拒绝
    checked = []  # 记录每次超时判定的进入编号

    def reject(ctx):
        """记录一次判定并继续留在当前状态"""
        checked.append(ctx.epoch)
        return False

    sm.timeout("a", 0.000001).on("a", "timeout", "b", guard=reject)
    sm.start()
    for count in (1, 2):
        deadline = time.monotonic() + 5  # 有限等待当前进入轮次首次超时
        while len(checked) < count:
            assert sm.tick() == "a" and time.monotonic() < deadline
        for _ in range(8):
            assert sm.tick() == "a"
        assert len(checked) == count
        sm.force("a")
    assert checked[0] != checked[1]
    sm.stop()


def test_bounded_submissions_across_distinct_states(attempts):
    """即使快速切换到多个不同状态，仍不允许无限增长的工作队列"""
    sm = Machine("s0")  # 每个状态对应一条独立动作
    started = [Event() for _ in range(5)]  # 已启动动作的同步信号
    gates = [Event() for _ in range(5)]  # 主线程逐一允许旧动作返回

    def work(ctx):
        """槽位占用期间不响应取消，模拟阻塞的底层接口"""
        index = int(ctx.state[1:])  # 从完整状态名提取动作编号
        started[index].set()
        assert gates[index].wait(timeout=5)

    for index in range(5):
        sm.action(f"s{index}")(work)
    try:
        sm.start()
        for index in range(4):
            assert started[index].wait(timeout=5)
            sm.force(f"s{index + 1}")
        assert len(attempts) == 4 and not started[4].is_set()
        gates[0].set()
        _wait_for_submission(sm, attempts, 5)
        assert started[4].wait(timeout=5)
    finally:
        for gate in gates:
            gate.set()
        sm.stop()


@pytest.mark.parametrize(
    "options, error",
    [
        ({"timeout": True}, TypeError),
        ({"timeout": -1}, ValueError),
        ({"timeout": 0}, ValueError),
        ({"timeout": float("inf")}, ValueError),
        ({"retry_delay": float("nan")}, ValueError),
        ({"retry_delay": -1}, ValueError),
        ({"retries": True}, TypeError),
        ({"retries": 0.1}, TypeError),
        ({"retries": -1}, ValueError),
        ({"success": "$invalid"}, ValueError),
        ({"failure": ""}, ValueError),
    ],
)
def test_invalid_action_configuration(options, error):
    """配置错误在启动前抛出，不应增加孤立状态"""
    sm = Machine("a")  # 验证失败后保留原始图
    before = sm.graph()  # 对照无效声明前后的图
    with pytest.raises(error):
        sm.action("bad", **options)(lambda: None)
    assert sm.graph() == before


def test_registration_checks_and_no_owner_retention():
    """拒绝非法签名和重复声明，持有装饰器时也不会保留机器"""
    sm = Machine("a")  # 验证注册边界和对象生命周期
    decorate = sm.action("a")  # 保存装饰器供销毁后检查
    with pytest.raises(TypeError, match="context"):
        decorate(lambda x, y: None)

    def generator():
        """误传生成器时不能只创建生成器对象而不执行动作"""
        yield "done"

    with pytest.raises(TypeError, match="generator"):
        decorate(generator)
    decorate(lambda: 42)
    with pytest.raises(ValueError, match="Duplicate"):
        sm.action("a")(lambda: 0)
    with pytest.raises(ValueError, match="seconds"):
        sm.timeout("a", 0)
    sm.timeout("a", 1)
    with pytest.raises(ValueError, match="Duplicate"):
        sm.timeout("a", 2)
    sm.start()
    sm.stop()
    with pytest.raises(RuntimeError, match="before starting"):
        sm.timeout("a", 3, "new")
    with pytest.raises(RuntimeError, match="before starting"):
        sm.action("b")(lambda: None)
    machine = weakref.ref(sm)  # 记录机器寿命，不持有强引用
    del sm
    gc.collect()
    assert machine() is None
    with pytest.raises(RuntimeError, match="no longer exists"):
        decorate(lambda: 0)


def test_collecting_machine_cancels_active_job():
    """用户忘记停机且持有装饰器时，后台任务仍能收到机器回收信号"""
    sm = Machine("a")  # 没有用户代码捕获机器自身
    started = Event()  # 确认机器回收前工作线程已经进入等待
    ended = Event()  # 仅在收到实际取消通知时设置
    decorate = sm.action("a")  # 保留注册器，确认没有间接持有机器

    @decorate
    def wait(ctx):
        """阻塞等待驱动线程的取消通知"""
        started.set()
        if ctx.cancel_event.wait(timeout=5):
            ended.set()

    sm.start()
    assert started.wait(timeout=5)
    machine = weakref.ref(sm)  # 后台任务不能通过框架引用长期持有机器
    del sm
    gc.collect()
    assert machine() is None and ended.wait(timeout=3)


@pytest.mark.parametrize("action_first", [True, False])
def test_action_position_independent_of_declaration_order(action_first, attempts):
    """动作必须等用户进入钩子全部返回才提交，退出钩子能直接等待协作取消"""
    sm = Machine("idle", {"idle": {"go": "work"}, "work": {"abort": "idle"}})  # 可中断动作
    started = Event()  # 确保观察的是已经执行的后台任务
    cancelled = Event()  # 工作线程确认收到了取消信号
    observed = []  # 后台程序看到的原始输入

    def execute(ctx):
        """读取进入时的快照，阻塞等待取消请求"""
        observed.append(ctx)
        started.set()
        if ctx.cancel_event.wait(timeout=5):
            cancelled.set()

    if action_first:
        sm.action("work")(execute)

    @sm.enter("work")
    def enter(ctx):
        """用户更新自己的参数副本时，任务已准备好但绝不能提前启动"""
        assert not attempts
        ctx.params["target"] = "changed"  # 修改普通回调的参数不影响动作快照

    @sm.exit("work")
    def leave():
        """退出时应已发出通知，等待动作收尾不应导致两个线程相互等待"""
        assert observed[0].cancelled and cancelled.wait(timeout=3)

    if not action_first:
        sm.action("work")(execute)
    try:
        assert sm.graph() == sm.graph() and not attempts
        assert sm.send("go", target="original") == "work"
        assert started.wait(timeout=5)
        assert len(attempts) == 1 and observed[0].params["target"] == "original"
        assert sm.send("abort") == "idle" and cancelled.is_set()
    finally:
        sm.stop()


@pytest.mark.parametrize("action_first", [True, False])
def test_failed_entry_never_submits_action(action_first, attempts):
    """进入钩子抛错时不提交物理命令，下次启动应正常运行一次"""
    sm = Machine("work", {"work": {"done": "end"}})  # 第一次进入失败
    prepared = []  # 记录执行准备的次数

    def command():
        """模拟只允许在准备成功后执行的业务动作"""
        return 42

    if action_first:
        sm.action("work")(command)

    @sm.enter("work")
    def prepare():
        """首次校验不通过"""
        prepared.append(True)
        if len(prepared) == 1:
            raise ValueError("not ready")

    if not action_first:
        sm.action("work")(command)
    try:
        with pytest.raises(ValueError, match="not ready"):
            sm.start()
        assert not attempts and not sm.running and sm.action_result("work") is None
        _drive_until(sm, "end")
        assert len(attempts) == 1 and sm.action_result("work").value == 42
    finally:
        sm.stop()


def test_action_result_reset_before_enter_and_committed_after_updates(attempts):
    """图预览不会装配重复钩子，重入时先清除旧结果再执行用户回调"""
    sm = Machine("a", {"a": {"done": "b"}, "b": {"again": "a"}})  # 同一状态执行两轮
    records = []  # 用户钩子观察到的结果
    sm.action("a")(lambda ctx: ctx.epoch)
    sm.graph()
    sm.graph("dot")

    @sm.enter("a")
    @sm.update("a")
    def observe():
        """进入时看不到旧结果，更新时尚未结算本轮动作"""
        records.append(sm.action_result("a"))

    try:
        sm.start()
        attempts[0].result(timeout=5)
        assert sm.tick() == "b"
        first = sm.action_result("a")  # 第一次结算记录
        sm.send("again")
        _wait_for_submission(sm, attempts, 2)
        attempts[1].result(timeout=5)
        if sm.state == "a":
            assert sm.tick() == "b"
        assert len(attempts) == 2 and sm.action_result("a").value != first.value
        assert len(records) >= 4 and all(item is None for item in records)
    finally:
        sm.stop()


@pytest.mark.parametrize("failed", [False, True])
def test_saved_decorator_and_traceback_do_not_keep_idle_worker_alive(failed):
    """外部保存的装饰器、失败记录及原始异常栈不能保留空闲线程池"""
    sm = Machine("a", {"a": {"done": "b", "failed": "b"}})  # 仅执行一次动作
    workers = []  # 只检查本机工作线程，不依赖其他测试的线程数量
    decorate = sm.action("a")  # 保存装饰器到机器销毁之后
    gate = Event()  # 等待提交和完成回调注册，再允许工作任务抛错

    @decorate
    def work():
        """记录实际执行任务的线程"""
        workers.append(current_thread())
        assert gate.wait(timeout=5)
        if failed:
            raise ValueError("failed")
        return 42

    sm.start()
    gate.set()
    _drive_until(sm, "b")
    reference = weakref.ref(sm)  # 外部没有指向机器的强引用
    pool = weakref.ref(sm._actions._pool)  # 旧结果不能通过完成回调保留整个工作池
    result = sm.action_result("a")  # 供机器销毁后分析的原始错误或成功结果
    del sm
    gc.collect()
    workers[0].join(timeout=3)
    assert reference() is None and pool() is None and not workers[0].is_alive()
    if failed:
        assert isinstance(result.error, ValueError) and result.error.__traceback__ is not None
    else:
        assert result.value == 42
    with pytest.raises(RuntimeError, match="no longer exists"):
        decorate(work)


@pytest.mark.parametrize("nested", [False, True])
def test_unresolved_return_is_failed_not_completed(nested):
    """未解析的工作句柄和嵌套协程不能谎报动作成功，也不能留下未等待的协程"""
    sm = Machine("a", {"a": {"done": "wrong", "failed": "b"}})  # 明确区分两个结果
    values = []  # 验证嵌套协程已经被主动关闭

    async def outer():
        """故意漏掉一次等待"""
        values.append(asyncio.sleep(0))
        return values[-1]

    sm.action("a")(outer if nested else lambda: Future())
    try:
        _drive_until(sm, "b")
        assert isinstance(sm.action_result("a").error, TypeError)
        if nested:
            assert inspect.getcoroutinestate(values[0]) == inspect.CORO_CLOSED
    finally:
        sm.stop()


@pytest.mark.parametrize("asynchronous", [False, True])
def test_action_control_flow_exception_is_propagated(asynchronous):
    """中断不能被重试策略转换为失败转移，原始异常在驱动线程抛回"""
    sm = Machine("a", {"a": {"failed": "wrong"}})  # 即使配置重试也不能吞掉中断
    interrupt = KeyboardInterrupt("halt")  # 核对原始异常身份
    calls = []  # 每次执行只允许进入一次

    def fail():
        """模拟工作任务引发的中断"""
        calls.append(True)
        raise interrupt

    async def fail_async():
        """在协程恢复后抛出同一个中断"""
        await asyncio.sleep(0)
        fail()

    sm.action("a", retries=3)(fail_async if asynchronous else fail)
    try:
        with pytest.raises(KeyboardInterrupt) as caught:
            _drive_until(sm, "wrong")
        assert caught.value is interrupt and calls == [True]
        assert not sm.running and sm.action_result("a") is None
    finally:
        sm.stop()
