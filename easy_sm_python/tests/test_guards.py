"""验证条件转移的顺序、层级、异常和回调所有权"""

import gc
import weakref

import pytest

from easy_sm import Machine


@pytest.mark.parametrize(
    "feet, allowed, expected, calls",
    [
        (4, True, "jump", ["ready"]),
        (3, True, "adjust", ["ready", "retry"]),
        (3, False, "hold", ["ready", "retry"]),
    ],
)
def test_guard_order_and_fallback(feet, allowed, expected, calls):
    """消费事件时按注册顺序求值，首个通过的条件阻止后续求值"""
    sm = Machine("bridge")  # 用同一事件驱动有序分支
    seen = []  # 区分实际运行的条件和短路的条件

    def ready(ctx):
        """按本次传入的足底数量判断能否跳下"""
        seen.append("ready")
        assert ctx.event == "check" and ctx.state == "bridge"
        assert ctx.dt == 0 and ctx.elapsed >= 0 and ctx.epoch > 0
        return ctx.params.pop("feet") == 4

    def retry(ctx):
        """读取独立参数快照以及事件出队时的共享数据"""
        seen.append("retry")
        assert ctx.params["feet"] == feet and ctx.data is sm.data
        return ctx.data["allowed"]

    sm.on("bridge", "check", "jump", guard=ready)
    sm.on("bridge", "check", "adjust", guard=retry).on("bridge", "check", "hold")
    assert "jump" in sm.graph() and not seen
    sm.post("check", feet=feet)
    sm.data["allowed"] = allowed  # 排队后再更新本次允许重试的标记
    assert not seen
    assert sm.process_events() == expected
    assert seen == calls


@pytest.mark.parametrize(
    "accept, target, sources",
    [
        ("global", "stop", ["stage/a"]),
        ("leaf", "stage/b", ["stage/a", "stage/a"]),
        ("parent", "done", ["stage/a", "stage/a", "stage"]),
        ("none", "stage/a", ["stage/a", "stage/a", "stage"]),
    ],
)
def test_guard_bubbles_to_parent(accept, target, sources):
    """全局、叶子、父级依次检查，全部拒绝时保持原状态"""
    rules = {"stage": {"$initial": "a", "$states": {"a": {}, "b": {}}}}  # 赛段与两个子状态
    sm = Machine("stage", rules)  # 子状态目标使用同级短名称
    snapshots = []  # 保存守卫实际收到的状态快照

    def condition(level):
        """构建只对指定层级放行的守卫"""

        def evaluate(ctx):
            """记录匹配上下文并检查是否接受本条转移"""
            snapshots.append(ctx)
            return ctx.params["level"] == level

        return evaluate

    sm.on("stage", "next", "done", guard=condition("parent"))
    sm.on("stage/a", "next", "b", guard=condition("leaf"))
    sm.on("*", "next", "stop", guard=condition("global"))
    assert sm.send("next", level=accept) == target
    assert [ctx.state for ctx in snapshots] == sources
    assert all(ctx.path == ["stage", "stage/a"] for ctx in snapshots)
    with pytest.raises(RuntimeError):
        snapshots[-1].post("stale")


def test_guard_error_aborts_fallback_and_allows_restart():
    """守卫抛错要立刻停止匹配并抛回同一异常，重新启动后仍可消费新事件"""
    sm = Machine("seek")  # 有守卫和回退两种可能路径
    failure = LookupError("target missing")  # 核对抛回的异常对象身份
    calls = []  # 检查异常发生时同组后续规则不会被评估

    def fail_once():
        """第一次零参数调用抛错，第二次按正常流程放行"""
        calls.append("check")
        if len(calls) == 1:
            raise failure
        return True

    sm.on("seek", "found", "hit", guard=fail_once)
    sm.on("seek", "found", "retry", guard=lambda: pytest.fail("unexpected fallback"))
    sm.on("seek", "found", "wait")
    with pytest.raises(LookupError) as caught:
        sm.send("found")
    assert caught.value is failure
    assert not sm.running and sm.state is None and calls == ["check"]
    assert sm.send("found") == "hit"
    assert calls == ["check", "check"]


@pytest.mark.parametrize("invalid", [None, 1, "yes"])
def test_guard_result_must_be_bool(invalid):
    """缺省返回值和可隐式转换的值均不能作为条件结果"""
    sm = Machine("idle")  # 检查类型错误和普通回调异常一致的停机语义
    sm.on("idle", "go", "moving", guard=lambda: invalid)
    with pytest.raises(TypeError, match="bool"):
        sm.send("go")
    assert not sm.running


def test_guard_validation_and_failed_registration():
    """无条件分支封闭同组声明，无效条件和目标不会破坏图结构"""
    sm = Machine("idle", {"idle": {"go": "moving"}})  # 原有无条件字典规则
    original = sm.graph()  # 记录所有注册失败前的状态图

    async def pending():
        """故意误传异步函数"""
        return True

    for invalid in (False, lambda a, b: True, pending):
        with pytest.raises(TypeError):
            sm.on("idle", "check", "invalid", guard=invalid)
    with pytest.raises(ValueError, match="Duplicate"):
        sm.on("idle", "go", "invalid", guard=lambda: True)
    with pytest.raises(ValueError, match="path"):
        sm.on("idle", "check", "unknown/child", guard=lambda: True)
    assert sm.graph() == original
    sm.on("idle", "check", "blocked", guard=lambda: False)
    sm.on("idle", "check", "waiting")
    with pytest.raises(ValueError, match="Duplicate"):
        sm.on("idle", "check", "unreachable", guard=lambda: True)
    assert sm.send("check") == "waiting"
    with pytest.raises(RuntimeError, match="before starting"):
        sm.on("waiting", "retry", "idle", guard=lambda: True)


def test_guard_can_capture_its_machine_without_leaking():
    """原生守卫只保存索引，引用所属状态机的闭包仍可被循环回收"""

    def create():
        """仅返回弱引用，不保留外部所有者"""
        sm = Machine("idle")  # 回调通过闭包引用机器本身
        sm.on("idle", "check", "done", guard=lambda: sm.running)
        assert sm.send("check") == "done"
        return weakref.ref(sm)

    reference = create()  # 观察机器是否由原生闭包意外保留
    gc.collect()
    assert reference() is None
