"""验证原生分层状态机的转移、执行世代和历史语义"""

import pytest

from easy_sm import Machine


def test_patrol_and_callback_order():
    """从巡检叶子冒泡到父状态转移，充电结束后恢复深历史"""
    # 复合巡检状态与全局急停共同组成测试图
    sm = Machine(
        "idle",
        {
            "idle": {"start": "patrol"},
            "patrol": {
                "$initial": "moving",
                "$history": "deep",
                "$states": {
                    "moving": {"arrived": "inspecting"},
                    "inspecting": {"done": "moving"},
                },
                "low": "charging",
            },
            "charging": {"full": "patrol"},
            "*": {"emergency": "estop"},
            "estop": {},
        },
    )
    events = []  # 比较生命周期回调和路径顺序

    @sm.enter("patrol")
    @sm.enter("patrol/moving")
    @sm.enter("patrol/inspecting")
    def enter(ctx):
        """记录由父到子的进入顺序"""
        events.append(("enter", ctx.state, ctx.path))

    @sm.exit("patrol")
    @sm.exit("patrol/moving")
    @sm.exit("patrol/inspecting")
    def leave(ctx):
        """记录由子到父的离开顺序"""
        events.append(("exit", ctx.state, ctx.path))

    assert sm.send("start") == "patrol/moving"
    assert sm.path == ["patrol", "patrol/moving"]
    assert sm.send("arrived") == "patrol/inspecting"
    assert sm.send("low") == "charging"
    assert events == [
        ("enter", "patrol", ["patrol"]),
        ("enter", "patrol/moving", ["patrol", "patrol/moving"]),
        ("exit", "patrol/moving", ["patrol", "patrol/moving"]),
        ("enter", "patrol/inspecting", ["patrol", "patrol/inspecting"]),
        ("exit", "patrol/inspecting", ["patrol", "patrol/inspecting"]),
        ("exit", "patrol", ["patrol"]),
    ]
    assert sm.send("full") == "patrol/inspecting"
    assert sm.send("emergency") == "estop"
    assert sm.force("patrol/moving") == "patrol/moving"


@pytest.mark.parametrize(
    "mode, expected", [("none", "p/a"), ("shallow", "p/b/c"), ("deep", "p/b/d")]
)
def test_history_stop_and_reset(mode, expected):
    """两层复合状态可以区分无历史、浅历史和深历史"""
    # 历史策略只设置在顶层，以区分恢复一层与完整路径
    sm = Machine(
        "p",
        {
            "p": {
                "$initial": "a",
                "$history": mode,
                "$states": {
                    "a": {"go": "b"},
                    "b": {"$initial": "c", "$states": {"c": {"next": "d"}, "d": {}}},
                },
                "out": "o",
            },
            "o": {"back": "p"},
        },
    )
    assert sm.send("go") == "p/b/c"
    assert sm.send("next") == "p/b/d"
    assert sm.send("out") == "o"
    assert sm.send("back") == expected
    sm.switch("p/b/d")
    sm.stop()
    sm.start()
    assert sm.state == expected
    sm.reset()
    sm.start()
    assert sm.state == "p/a"


@pytest.mark.parametrize("reverse", [False, True])
def test_relative_names_and_forward_declarations(reverse):
    """同名子状态优先，顶层隐式目标的解析与字典顺序无关"""
    # 两个不同层级各有一个名为 b 的状态
    rules = {
        "p": {
            "$initial": "a",
            "$states": {"a": {"next": "b", "finish": "done"}, "b": {}},
        },
        "b": {},
        "idle": {"end": "done"},
    }
    if reverse:
        rules = dict(reversed(list(rules.items())))  # 交换顶层声明次序
    sm = Machine("p", rules)  # 混合字典与逐条注册
    sm.on("p/b", "back", "a")
    sm.on("done", "resume", "p/b")
    assert sm.send("next") == "p/b"
    assert sm.send("back") == "p/a"
    assert sm.send("finish") == "done"
    assert sm.send("resume") == "p/b"


def test_stale_child_update_is_discarded():
    """父状态的更新先触发离开后，旧子状态的事件不能命中新状态"""
    # 只有过期结果被错误消费时才会抵达 bad
    sm = Machine(
        "p",
        {
            "p": {"$initial": "a", "$states": {"a": {}}, "leave": "next"},
            "next": {"expired": "bad"},
        },
    )
    updates = []  # 记录更新顺序和当前活跃路径

    @sm.update("p")
    def parent(ctx):
        """优先请求离开整个复合状态"""
        updates.append((ctx.state, ctx.path))
        return "leave"

    @sm.update("p/a")
    def child(ctx):
        """向同一周期的事件队列提交子状态结果"""
        updates.append((ctx.state, ctx.path))
        return "expired"

    assert sm.tick() == "next"
    assert updates == [("p", ["p", "p/a"]), ("p/a", ["p", "p/a"])]
    assert sm.tick() == "next"
