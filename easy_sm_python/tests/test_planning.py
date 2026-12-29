"""验证单步任务选择的时间预算、评分优先级和状态机集成"""

from dataclasses import FrozenInstanceError
from fractions import Fraction
from math import inf, nan

import pytest

from easy_sm import Machine, Task, choose_task


def test_choose_task_with_travel_and_reserve():
    """先过滤不可执行或超预算的候选，再比较包含路程的单位时间收益"""
    # 近处收益较低，远处任务仅在行进速度足够时更划算
    tasks = [
        Task("disabled", 1, reward=100, enabled=False),
        Task("near", 2, reward=4),
        Task("far", 1, distance=6, reward=10),
        Task("over_budget", 5, reward=100),
    ]
    assert choose_task(tasks, remaining=6, speed=2, reserve=2) == "far"
    assert choose_task(tasks, remaining=6, speed=1, reserve=2) == "near"
    assert choose_task(tasks, remaining=6, speed=2, reserve=5) is None
    assert choose_task(tasks, remaining=2, reserve=2) is None
    assert choose_task(tasks, remaining=1, reserve=2) is None
    assert choose_task([], remaining=30) is None


def test_ties_prefer_shorter_then_input_order():
    """收益率相同优先较短任务，时间也相同时保留首次命中的事件"""
    # 三项均为每秒两分，其中纯行进任务不需要原地执行时间
    tasks = [
        Task("slow", 3, reward=6),
        Task("travel", 0, distance=2, reward=4),
        Task("stay", 2, reward=4),
    ]
    assert choose_task(iter(tasks), remaining=3) == "travel"
    assert choose_task(reversed(tasks), remaining=3) == "stay"
    assert choose_task([Task("zero", 1, reward=0)], remaining=1) == "zero"


def test_custom_score_calls_only_feasible_tasks_once():
    """评分函数只接收符合预算的任务和预计总秒数，可使用负分"""
    costs = []  # 每次实际参与评分的任务和耗时
    tasks = [
        Task("blocked", 1, enabled=False),
        Task("long", 3, reward=100),
        Task("short", 1, distance=2),
        Task("late", 4),
    ]

    def prefer_speed(task, cost):
        """忽略默认收益，将耗时作为惩罚项"""
        costs.append((task.event, cost))
        return -cost

    assert choose_task(iter(tasks), remaining=4, speed=2, reserve=1, score=prefer_speed) == "short"
    assert costs == [("long", 3), ("short", 2)]


def test_choose_task_as_update_result():
    """在更新回调中直接返回事件，时间不足时不改变状态"""
    sm = Machine("plan", {"plan": {"shoot": "goal"}})  # 仅允许一次任务切换
    tasks = [Task("shoot", 3)]  # 在重复更新之间复用不可变候选
    sm.data["remaining"] = 2  # 首次更新没有可行任务

    @sm.update("plan")
    def plan(ctx):
        """读取当前预算，选择的事件交由核心处理"""
        return choose_task(tasks, remaining=ctx.data["remaining"])

    assert sm.tick() == "plan"
    sm.data["remaining"] = 3  # 调整模拟预算到恰好可执行
    assert sm.tick() == "goal"


def test_task_validation_and_immutability():
    """任务注册时检查事件、非负数、布尔标记和零总耗时"""
    task = Task("valid", 1)  # 检查不可变性
    with pytest.raises(FrozenInstanceError):
        task.reward = 5
    with pytest.raises(TypeError):
        Task("valid", 1, 2)
    with pytest.raises(TypeError, match="enabled"):
        Task("valid", 1, enabled=1)
    with pytest.raises(ValueError, match="zero"):
        Task("instant", 0)
    for event in ("", "$states", "__sm.internal"):
        with pytest.raises(ValueError):
            Task(event, 1)
    for name in ("duration", "distance", "reward"):
        for bad in (-1, inf, nan):
            with pytest.raises(ValueError, match=name):
                Task("invalid", **{"duration": 1, name: bad})
        with pytest.raises(TypeError, match=name):
            Task("invalid", **{"duration": 1, name: True})


def test_other_real_numbers_and_overflow():
    """接收可表示的实数，在转换或收益率溢出时明确报错"""
    task = Task("short", Fraction(1, 2), distance=Fraction(1, 4))  # 使用非内置实数输入
    assert choose_task([task], remaining=1, speed=Fraction(1, 2)) == "short"
    with pytest.raises(ValueError, match="finite"):
        Task("huge", 10**500)
    with pytest.raises(ValueError, match="finite"):
        choose_task([Task("overflow", 0.01, reward=1e308)], remaining=1)


def test_invalid_budget_and_score():
    """验证异常输入和自定义评分，不把错误数据误当成候选任务"""
    tasks = [Task("valid", 1)]  # 预算正好可容纳的任务
    for name in ("remaining", "speed", "reserve"):
        for bad in (-1, inf, nan):
            with pytest.raises(ValueError, match=name):
                choose_task(tasks, **{"remaining": 1, name: bad})
        with pytest.raises(TypeError, match=name):
            choose_task(tasks, **{"remaining": 1, name: "1"})
    with pytest.raises(ValueError, match="speed"):
        choose_task(tasks, remaining=1, speed=0)
    with pytest.raises(TypeError, match="Task"):
        choose_task(["invalid"], remaining=1)
    with pytest.raises(TypeError, match="score"):
        choose_task(tasks, remaining=1, score=False)
    with pytest.raises(TypeError, match="score"):
        choose_task(tasks, remaining=1, score=lambda task, cost: True)
    with pytest.raises(ValueError, match="score"):
        choose_task(tasks, remaining=1, score=lambda task, cost: nan)

    async def pending(task, cost):
        """模拟误传异步评分函数"""
        return 1

    with pytest.raises(TypeError, match="synchronous"):
        choose_task(tasks, remaining=1, score=pending)
