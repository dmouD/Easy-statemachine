"""验证状态查询、原生转移观测、容量限制与离线回放"""

import gc
import json
import logging
import weakref
from dataclasses import FrozenInstanceError, asdict

import pytest

from easy_sm import Machine, Status, Transition, replay_trace


def test_status_and_candidate_events():
    """查询不会启动或冻结机器，不提前执行可能读取动态参数的条件"""
    sm = Machine("task", {"task": {"$initial": "move", "$states": {"move": {}}}})  # 层级路径
    assert sm.status() == Status(False, (), 0.0, ())
    sm.on("task/move", "go", "move", guard=lambda: pytest.fail("speculative guard"))
    sm.on("task", "pause", "paused")
    sm.on("*", "abort", "halt")
    assert sm.trace == () and not sm.running
    sm.start()
    before = sm.status()  # 先前的快照不会被随后的转移修改
    assert before.running and before.state == "task/move" and before.elapsed >= 0
    assert before.path == ("task", "task/move")
    assert set(before.events) == {"go", "pause", "abort"}
    assert sm.send("pause") == "paused"
    assert before.state == "task/move" and sm.status().state == "paused"
    assert sm.trace == ()
    sm.stop()
    assert sm.status() == Status(False, (), 0.0, ())


def test_capture_intermediate_transitions_and_rejections():
    """不能仅通过驱动前后叶子名称推断中间转移、自转移和拒绝"""
    sm = Machine("a", {"a": {"go": "b", "repeat": "a"}, "b": {"back": "a"}}, trace_capacity=3)
    sm.on("a", "check", "end", guard=lambda: False)
    observed = []  # 订阅者收到全部记录而缓存仅保留最后三条

    @sm.observe
    def receive(record):
        """一次驱动结算后，订阅者可以读取机器最终快照"""
        assert sm.status().state == "a"
        observed.append(record)

    @sm.enter("b")
    def chain(ctx):
        """进入中间状态就投递返回事件"""
        ctx.post("back")

    assert sm.graph() and not observed
    assert sm.send("go") == "a"
    initial = sm.trace  # 一次往返包含两个真实转移
    assert [(r.source, r.event, r.target) for r in initial] == [
        ("a", "go", "b"),
        ("b", "back", "a"),
    ]
    assert sm.send("unknown") == "a" and sm.trace == initial
    assert sm.send("repeat") == sm.send("check") == "a"
    assert [r.event for r in observed] == ["go", "back", "repeat", "check"]
    assert sm.trace == tuple(observed[-3:])
    assert all(isinstance(r, Transition) and r.elapsed >= 0 for r in observed)
    assert all(r.accepted and r.state == r.target for r in observed[:3])
    refusal = observed[-1]  # 守卫拒绝没有目标，回放仍停在原位置
    assert not refusal.accepted and refusal.reason == "Guard rejected"
    assert refusal.state == "a" and not refusal.target
    with pytest.raises(FrozenInstanceError):
        refusal.accepted = True
    assert [r.timestamp for r in observed] == sorted(r.timestamp for r in observed)
    sm.reset()
    assert sm.trace == tuple(observed[-3:])
    sm.send("go")
    assert observed[-2].timestamp >= refusal.timestamp
    sm.stop()


def test_live_observer_errors_are_isolated(caplog):
    """只订阅而不保留记录，拒绝重入并隔离订阅者的错误"""
    sm = Machine("a", {"a": {"go": "b"}})  # 默认缓存容量为零
    seen = []  # 下一个订阅者仍能收到本条记录

    @sm.observe
    def broken(record):
        """故意尝试从订阅者递归进入驱动"""
        sm.tick()

    sm.observe(seen.append)
    assert sm.send("go") == "b"
    assert len(seen) == 1 and seen[0].target == "b" and not sm.trace
    assert "already being driven" in caplog.text
    with pytest.raises(RuntimeError, match="before starting"):
        sm.observe(seen.append)
    sm.stop()


def test_trace_copy_does_not_retain_machine_or_payload():
    """导出的记录与用户对象的寿命无关，即使订阅者闭包捕获机器"""

    class Payload:
        """供弱引用检查的数据"""

    def run():
        """制造带有用户数据的转移并保留只读记录"""
        sm = Machine("a", {"a": {"go": "b"}}, trace_capacity=2)  # 观测闭包引用机器
        payload = Payload()  # 触发事件参数不能进入记录
        sm.observe(lambda record: sm.state)
        sm.send("go", detail=payload)
        return weakref.ref(sm), weakref.ref(payload), sm.trace

    machine, payload, trace = run()  # 仅保留弱引用和转移快照
    gc.collect()
    assert machine() is payload() is None and trace[0].target == "b"


def test_trace_replay_is_offline_and_preserves_unicode(tmp_path):
    """回放只读取元数据，原机器可停机且不会重复动作"""
    sm = Machine("等待", {"等待": {"开始": "执行"}}, trace_capacity=10)  # 使用中文状态名
    calls = []  # 确认回放不会触发业务函数
    sm.enter("执行")(lambda: calls.append("run"))
    sm.send("开始", secret="private", payload=object())
    sm.switch("等待")
    sm.force("执行")
    sm.stop()
    path = tmp_path / "记录.jsonl"  # 离线回放文件
    sm.save_trace(path)
    content = path.read_text(encoding="utf-8")  # 不能泄漏用户参数
    assert "执行" in content and "private" not in content
    assert tuple(replay_trace(path)) == sm.trace
    assert [r.reason for r in sm.trace[1:]] == ["switch", "force"]
    assert [item.state for item in replay_trace(path)] == ["执行", "等待", "执行"]
    assert calls == ["run", "run"] and not sm.running


def test_replay_relative_time_and_validation(tmp_path, monkeypatch):
    """以首条记录为播放起点，校验时间轴及错误行号"""
    path = tmp_path / "events.jsonl"  # 输入文件来自另一台机器
    item = Transition(123.0, "a", "b", "go", True, "", 0.5)  # 记录不是从启动瞬间截取
    first = json.dumps(asdict(item))  # 首条记录后两秒发生下一个事件
    second = json.dumps({**asdict(item), "timestamp": 125.0})
    path.write_text(first + "\n" + second + "\n", encoding="utf-8")
    delays = []  # 拦截休眠，避免测试依赖实际墙钟
    monkeypatch.setattr("easy_sm._monitor.time.sleep", delays.append)
    monkeypatch.setattr("easy_sm._monitor.time.monotonic", lambda: 100.0)
    assert len(list(replay_trace(path, speed=2))) == 2
    assert delays == [1.0]
    for invalid in (0, -2, True, float("inf"), float("nan"), 10**400):
        with pytest.raises(ValueError, match="speed"):
            list(replay_trace(path, speed=invalid))
    for bad in (
        first,
        "{}",
        "[]",
        "invalid",
        first.replace("true", "1"),
        first.replace("123.0", "NaN"),
    ):
        path.write_text(second + "\n" + bad, encoding="utf-8")
        with pytest.raises(ValueError, match="line 2"):
            list(replay_trace(path))


def test_status_uses_published_snapshot_in_callbacks():
    """生命周期中查询到的运行标志与路径应来自同一个已发布快照"""
    sm = Machine("a", {"a": {"move": "b"}})  # 观察启动、切换和停机三个时刻
    snapshots = []  # 进入时看到上次发布的快照

    @sm.enter("a")
    @sm.enter("b")
    @sm.exit("b")
    def record():
        """记录阶段边界上的运行信息"""
        snapshots.append(sm.status())

    sm.send("move")
    sm.stop()
    assert [r.state for r in snapshots] == [None, "a", "b"]
    assert all(r.running == bool(r.path) for r in snapshots)


def test_log_failure_preserves_original_error_and_trace(monkeypatch):
    """日志设备与观测者同时失效时，不影响业务错误和后续转移记录"""
    sm = Machine("a", {"a": {"go": "b"}, "b": {"next": "c"}}, trace_capacity=2)
    failure = LookupError("operation failed")  # 预期抛回驱动方的业务异常

    def broken(*args):
        """模拟观察者和日志设备写入失败"""
        raise OSError("offline")

    @sm.enter("b")
    def advance(ctx):
        """一批内继续进入下一状态"""
        ctx.post("next")

    @sm.enter("c")
    def fail():
        """原生层已接受转移，但进入目标状态时业务失败"""
        raise failure

    sm.observe(broken)
    monkeypatch.setattr(logging.getLogger("easy_sm._monitor"), "exception", broken)
    with pytest.raises(LookupError) as caught:
        sm.send("go")
    assert caught.value is failure and not sm.running
    assert [r.target for r in sm.trace] == ["b", "c"]


def test_capacity_applies_to_a_single_large_batch():
    """无实时订阅时只把本批最后几条记录转成交给用户的对象"""
    sm = Machine("idle", {"idle": {"loop": "idle", "end": "done"}}, trace_capacity=2)
    for _ in range(99):
        sm.post("loop")
    sm.post("end")
    assert sm.process_events() == "done"
    assert [r.event for r in sm.trace] == ["loop", "end"]


def test_monitor_configuration():
    """注册时拒绝无效容量和无法接受记录的回调"""
    for capacity in (-1, 1.5, True):
        with pytest.raises(ValueError, match="trace_capacity"):
            Machine("a", trace_capacity=capacity)
    sm = Machine("idle")  # 无观测需求时不创建记录缓冲区
    with pytest.raises(TypeError):
        sm.observe(lambda: None)
    with pytest.raises(TypeError):
        sm.observe(lambda a, b: None)
