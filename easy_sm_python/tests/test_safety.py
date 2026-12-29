"""验证声明诊断、异常传播、回调存活时间和并发保护"""

import gc
import weakref
from concurrent.futures import ThreadPoolExecutor
from threading import Event

import pytest

from easy_sm import Machine


@pytest.mark.parametrize(
    "initial, rules, error",
    [
        ("", {}, ValueError),
        ("root", {}, ValueError),
        ("*", {}, ValueError),
        ("a/b", {}, ValueError),
        ("a ", {}, ValueError),
        (None, {}, TypeError),
        ("a", "go", TypeError),
        ("a", ["abc"], ValueError),
        ("a", [("a", "b")], ValueError),
        ("a", {"a": "b"}, TypeError),
        ("a", {"a": {1: "b"}}, TypeError),
        ("a", {"a": {"go": None}}, TypeError),
        ("a", {"a": {"$typo": "b"}}, ValueError),
        ("a", {"a": {"go": "*"}}, ValueError),
        ("a", {"a": {"__sm.cmd.switch_task": "b"}}, ValueError),
        ("a", {"a": {"$history": "deep"}}, ValueError),
        ("a", {"a": {"$states": {}}}, ValueError),
        ("a", {"a": {"$states": {"x": {}}}}, ValueError),
        ("a", {"a": {"$states": {"x": {}}, "$initial": "y"}}, ValueError),
        ("a", {"a": {"$states": {"x": {}}, "$initial": "x", "$history": "bad"}}, ValueError),
        ("a", {"a": {"$states": {"x": {"go": "typo"}}, "$initial": "x"}}, ValueError),
        ("a", {"*": {"$initial": "a", "$states": {"a": {}}}}, ValueError),
    ],
)
def test_invalid_definitions(initial, rules, error):
    """在首次启动前报告非法声明"""
    with pytest.raises(error):
        Machine(initial, rules)


def test_invalid_registration_does_not_modify_the_graph():
    """失败的注册不能替换已有转移或遗留孤立节点"""
    sm = Machine("a", {"a": {"go": "b"}})  # 有效的初始图
    before = sm.graph()  # 记录执行错误操作前的状态图
    with pytest.raises(ValueError, match="Duplicate"):
        sm.on("a", "go", "c")
    with pytest.raises(ValueError, match="path"):
        sm.on("stray", "go", "bad/path")
    with pytest.raises(ValueError, match="path"):
        sm.enter("a/missing")(lambda: None)
    with pytest.raises(ValueError, match="Unknown"):
        sm.switch("stray")
    with pytest.raises(TypeError, match="target"):
        sm.force([])
    with pytest.raises(TypeError):
        sm.post(None)
    with pytest.raises(ValueError):
        sm.send("")
    with pytest.raises(TypeError, match="context"):
        sm.enter("c")(lambda one, two: None)
    for capacity in (0, -1, 1.2, True):
        with pytest.raises(ValueError, match="positive integer"):
            Machine("a", max_queue_size=capacity)
    assert sm.graph() == before and not sm.running
    assert sm.send("go") == "b"


@pytest.mark.parametrize("phase", ["initial", "enter", "exit", "stop", "reset", "update"])
@pytest.mark.parametrize("error_type", [TypeError, StopIteration, KeyboardInterrupt])
def test_original_exception_propagates_once(phase, error_type):
    """原始异常只抛出一次并安全停机，重新启动后可以继续运行"""
    sm = Machine("a", {"a": {"go": "b"}})  # 用同一条转移触发不同阶段的异常
    failure = error_type("callback failure")  # 必须原样抛回调用方的异常对象
    calls = []  # 验证回调不会因参数判定而重试

    def fail_once(ctx):
        """首次调用抛错，之后允许正常进入状态"""
        calls.append(ctx.state)
        if len(calls) == 1:
            raise failure

    if phase == "initial":
        sm.enter("a")(fail_once)
    elif phase == "enter":
        sm.enter("b")(fail_once)
    elif phase == "update":
        sm.update("a")(fail_once)
    else:
        sm.exit("a")(fail_once)
    with pytest.raises(error_type) as caught:
        if phase in ("stop", "reset"):
            sm.start()
            getattr(sm, phase)()
        elif phase == "update":
            sm.tick()
        else:
            sm.send("go")
    assert caught.value is failure
    assert len(calls) == 1 and not sm.running and sm.path == []
    assert sm.send("go") == "b"


def test_bad_callback_results():
    """拒绝异步和生成器回调并诊断非法更新结果"""
    sm = Machine("a")  # 同步接口不提供事件循环

    async def asynchronous():
        """模拟误用的异步业务函数"""

    def generator():
        """模拟带有生成器语法的业务函数"""
        yield "go"

    for handler in (asynchronous, generator):
        with pytest.raises(TypeError, match="synchronous"):
            sm.enter("a")(handler)
    sm.update("a")(lambda: 42)
    with pytest.raises(TypeError, match="event"):
        sm.tick()
    assert not sm.running


def test_release_cycles_and_stale_context():
    """保存的快照不能重启旧状态机，回调和入队参数形成的环可正常释放"""
    contexts = []  # 强引用快照以检查机器的实际寿命
    exits = []  # 析构不能重新调用用户退出函数

    def create():
        """构造自引用回调和携带机器自身的待处理事件"""
        sm = Machine("a")  # 回调闭包主动强引用当前机器

        @sm.enter("a")
        def save(ctx):
            """保存上下文且触发闭包引用"""
            assert sm.running
            contexts.append(ctx)

        @sm.exit("a")
        def leave():
            """记录显式停止产生的退出回调"""
            exits.append("left")

        sm.start()
        sm.stop()
        with pytest.raises(RuntimeError, match="active callback"):
            contexts[0].post("unexpected")
        assert not sm.running
        sm.post("queued", owner=sm)
        return weakref.ref(sm)

    reference = create()  # 弱引用用于观察释放，不能持有机器
    gc.collect()
    assert reference() is None
    assert contexts[-1].state == "a" and exits == ["left"]


def test_parameter_lifetime():
    """被拒绝、挤出、处理或清空的事件不再占有任意业务对象"""

    class Payload:
        """支持弱引用的参数对象"""

    sm = Machine("a", {"a": {"go": "b"}}, max_queue_size=1)  # 让第二次投递触发队列满
    for operation in ("process_events", "stop", "reset", "force"):
        payload = Payload()  # 单条事件独占的业务参数
        reference = weakref.ref(payload)  # 用于检查释放时机
        sm.post("unknown", obj=payload)
        del payload
        assert reference() is not None
        with pytest.raises(RuntimeError, match="QueueFull"):
            sm.post("unknown", obj=Payload())
        if operation == "force":
            sm.force("b")
        else:
            getattr(sm, operation)()
        gc.collect()
        assert reference() is None


def test_cross_thread_post_and_reentrant_drive():
    """回调暂时释放解释器锁时，其他线程可入队但不能并发驱动"""
    sm = Machine("a", {"a": {"go": "b"}, "b": {"finish": "c"}})  # 在中间状态等待并发投递
    entered = Event()  # 通知主线程回调已开始
    resume = Event()  # 通知回调可以结束
    seen = []  # 保存从其他线程传来的参数

    @sm.enter("b")
    def wait_for_post():
        """先检查同线程重入，再等待其他线程投递"""
        with pytest.raises(RuntimeError, match="post"):
            sm.send("finish")
        entered.set()
        assert resume.wait(timeout=5)

    @sm.enter("c")
    def record(ctx):
        """读取来自其他线程的事件参数"""
        seen.append(ctx.params["message"])

    with ThreadPoolExecutor(max_workers=1) as pool:
        result = pool.submit(sm.send, "go")  # 由工作线程执行阻塞回调
        try:
            assert entered.wait(timeout=5)
            for drive in (sm.tick, sm.stop, sm.reset, sm.start, sm.process_events):
                with pytest.raises(RuntimeError, match="already being driven"):
                    drive()
            sm.post("finish", message="ok")
        finally:
            resume.set()
        assert result.result(timeout=5) == "c"
    assert seen == ["ok"]


def test_post_while_stopping():
    """停止期间明确拒绝投递，避免退出回调重新启动机器"""
    sm = Machine("idle")  # 仅需要初始状态即可触发停止时退出

    @sm.exit("idle")
    def on_stop(ctx):
        """检查两种投递入口的停止提示"""
        with pytest.raises(RuntimeError, match="stopping"):
            sm.post("restart")
        with pytest.raises(RuntimeError, match="running machine"):
            ctx.post("restart")

    sm.start()
    sm.stop()
    assert not sm.running
