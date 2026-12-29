"""验证安装后的公共接口、三种写法以及事件驱动行为"""

from importlib.metadata import version

import pytest

from easy_sm import Context, Machine


def test_installed_package():
    """确保运行测试的是带有发行元数据和原生扩展的包"""
    from easy_sm import _native

    assert version("easy-statemachine")
    assert _native.__file__.endswith((".pyd", ".so"))


@pytest.mark.parametrize(
    "rules",
    [
        {"idle": {"go": "moving"}, "moving": {"stop": "idle"}},
        [("idle", "go", "moving"), ("moving", "stop", "idle")],
        [["idle", "go", "moving"], ["moving", "stop", "idle"]],
        None,
    ],
)
def test_equivalent_forms_and_wildcard(rules):
    """字典、三元组和命令式注册都可与装饰器及全局规则混用"""
    sm = Machine("idle", rules)  # 首次驱动前允许补充规则
    if rules is None:
        sm.on("idle", "go", "moving").on("moving", "stop", "idle")
    sm.on("*", "sos", "estop")
    sm.on("idle", "sos", "moving")
    calls = []  # 验证回调顺序和叠加装饰器

    @sm.enter("idle")
    @sm.exit("moving")
    def mark():
        """记录零参数函数的调用"""
        calls.append("mark")

    @sm.enter("moving")
    def enter(ctx):
        """记录带上下文的函数调用"""
        calls.append(ctx.state)

    @sm.enter("moving")
    def after():
        """确认同一阶段的多个回调依次执行"""
        calls.append("after")

    assert sm.state is None and not sm.running and sm.path == []
    assert calls == []
    assert sm.send("go") == "moving"
    assert sm.path == ["moving"]
    assert sm.send("stop") == "idle"
    assert calls == ["mark", "moving", "after", "mark", "mark"]
    assert sm.send("unknown") == "idle"
    assert sm.send("sos") == "estop"
    assert mark.__name__ == "mark"


def test_event_data_and_update():
    """参数跟随触发转移，共享字典跨状态持续存在，更新结果作为事件处理"""
    # 中文状态名和事件名应完整穿过原生扩展
    sm = Machine("空闲", {"空闲": {"出发": "巡检"}, "巡检": {"低电量": "充电"}})
    sm.data["battery"] = 85  # 首次更新时电量充足
    snapshots: list[Context] = []  # 保存每个阶段的快照

    @sm.enter("空闲")
    @sm.exit("空闲")
    @sm.enter("巡检")
    def record(ctx):
        """记录进入和退出的触发参数"""
        snapshots.append(ctx)

    @sm.update("巡检")
    def battery(ctx):
        """低电量时返回转移事件，其他周期没有事件"""
        snapshots.append(ctx)
        if ctx.data["battery"] < 20:
            return "低电量"

    target = ["A点", "B点"]  # 原样传递任意 Python 对象
    sm.post("出发", speed=1.5, target=target, event="业务字段", other=None)
    assert sm.state == "空闲" and len(snapshots) == 1
    assert snapshots[0].params == {} and snapshots[0].event is None
    assert sm.process_events() == "巡检"
    assert len(snapshots) == 3
    for ctx in snapshots[1:]:
        assert ctx.event == "出发" and ctx.params["target"] is target
        assert ctx.params == {"speed": 1.5, "target": target, "event": "业务字段", "other": None}
        assert ctx.data is sm.data
    assert sm.tick() == "巡检"
    assert snapshots[-1].params == {} and snapshots[-1].event is None
    assert snapshots[-1].dt >= 0 and snapshots[-1].elapsed >= 0
    assert snapshots[-1].epoch == snapshots[-2].epoch
    sm.data["battery"] = 12  # 下一次更新需要回充
    assert sm.tick() == "充电"
    sm.reset()
    assert sm.state is None and sm.data["battery"] == 12
    assert snapshots[2].state == "巡检"


def test_post_in_callbacks_and_delayed_tick():
    """回调可排队后续事件，处理事件本身不触发周期更新"""
    # 每条转移由不同阶段投递的事件触发
    sm = Machine("a", {"a": {"go": "b"}, "b": {"next": "c"}, "c": {"done": "d"}})
    calls = []  # 记录回调内外的执行顺序

    @sm.exit("a")
    def exiting(ctx):
        """在退出回调投递后续事件，留给下一步处理"""
        ctx.post("next", answer=42)
        calls.append(ctx.state)

    @sm.enter("c")
    def arrived(ctx):
        """读取退出回调投递的参数"""
        calls.append(ctx.params["answer"])

    @sm.update("c")
    def finish():
        """仅由周期驱动触发"""
        return "done"

    assert sm.send("go") == "c"
    assert calls == ["a", 42]
    assert sm.tick() == "d"


def test_switch_force_and_graph():
    """图导出不启动机器，直接切换使用核心的任务参数与抢占语义"""
    sm = Machine("idle")  # 状态可由回调自动注册
    seen = []  # 记录任务切换参数
    assert "stateDiagram-v2" in sm.graph()
    assert not sm.running

    @sm.enter("other")
    def capture(ctx):
        """记录直接切换时的目标业务参数"""
        seen.append(ctx.params)

    assert "digraph" in sm.graph("dot") and "other" in sm.graph()
    with pytest.raises(ValueError, match="format"):
        sm.graph("html")
    with pytest.raises(ValueError, match="missing"):
        sm.switch("missing")
    assert not sm.running
    assert sm.switch("other", target="A") == "other"
    assert sm.force("idle") == "idle"
    assert sm.force("other", force=True) == "other"
    assert seen == [{"target": "A"}, {"force": True}]
    sm.start()
    assert sm.state == "other"
    sm.stop()
    sm.stop()
    sm.reset()
    assert not sm.running
    with pytest.raises(RuntimeError, match="before starting"):
        sm.on("idle", "new", "other")
    with pytest.raises(RuntimeError, match="before starting"):
        sm.update("other")(capture)


def test_bounded_processing_and_priority():
    """同步发送能处理默认单步上限以外的排队事件，并保持队列有界"""
    sm = Machine("a", {"a": {"go": "b"}})  # 超过核心默认单步的六十四个事件
    for _ in range(80):
        sm.post("unknown")
    assert sm.send("go") == "b"
    small = Machine("a", {"a": {"go": "b"}}, max_queue_size=1)  # 容量限制为一个事件
    small.post("go")
    with pytest.raises(RuntimeError, match="QueueFull"):
        small.send("other")
    assert small.state == "a"
    assert small.force("b") == "b"
    small.post("go")
    small.reset()
    assert small.tick() == "a"


def test_event_loop_is_bounded():
    """即使回调无限产生新事件，单次同步驱动仍有明确边界"""
    sm = Machine("a", {"a": {"go": "a"}}, max_queue_size=3)  # 每批最多三次自转移
    calls = []  # 记录外部自转移的进入次数

    @sm.enter("a")
    def repeat(ctx):
        """由第二次进入开始持续自投递"""
        calls.append(ctx.epoch)
        if ctx.event:
            ctx.post("go")

    assert sm.send("go") == "a"
    assert len(set(calls)) == 4
    sm.stop()
