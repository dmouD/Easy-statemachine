"""在当前时间预算内为状态机选择一个可执行的任务事件"""

from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import KW_ONLY, dataclass
from inspect import iscoroutine
from math import inf, isfinite

from ._definition import event_name
from ._validation import finite_number


def _nonnegative(value: float, name: str) -> float:
    """时长、距离和收益均不可为负"""
    number = finite_number(value, name)  # 经过类型和数值范围检查的输入
    if number < 0:
        raise ValueError(f"{name} must be non-negative")
    return number


@dataclass(frozen=True, slots=True)
class Task:
    """不可变候选任务，距离和速度使用同一长度单位"""

    event: str  # 选中后由调用方投递的事件名
    duration: float  # 不含路途的预计任务秒数
    _: KW_ONLY  # 可选参数必须通过关键字传入
    distance: float = 0.0  # 从当前位置到目标的距离
    reward: float = 1.0  # 任务成功的预期收益
    enabled: bool = True  # 当前是否允许执行

    def __post_init__(self) -> None:
        """首次构造时校验并固定字段，避免每轮规划重复检查"""
        event_name(self.event)
        if type(self.enabled) is not bool:
            raise TypeError("enabled must be a bool")
        object.__setattr__(self, "duration", _nonnegative(self.duration, "duration"))
        object.__setattr__(self, "distance", _nonnegative(self.distance, "distance"))
        object.__setattr__(self, "reward", _nonnegative(self.reward, "reward"))
        if self.duration == self.distance == 0:
            raise ValueError("duration and distance cannot both be zero")


def choose_task(
    tasks: Iterable[Task],
    *,
    remaining: float,
    speed: float = 1.0,
    reserve: float = 0.0,
    score: Callable[[Task, float], float] | None = None,
) -> str | None:
    """单遍选择预算内单位时间收益最高的事件，无候选时返回 None

    预计秒数为任务耗时加上距离除以速度。仅对启用且不超出剩余时间减去预留时间的任务
    调用可选的同步评分函数，传入任务和预计秒数。分数相同时优先较快者，再按输入顺序
    """
    # 扣除预留秒数后，本次选择可用的时间上限
    budget = _nonnegative(remaining, "remaining") - _nonnegative(reserve, "reserve")
    speed = finite_number(speed, "speed")  # 每秒可行进的距离
    if speed <= 0:
        raise ValueError("speed must be positive")
    if score is not None and not callable(score):
        raise TypeError("score must be callable")
    if budget <= 0:
        return None

    best_event: str | None = None  # 当前最优任务的事件名
    best_score = -inf  # 自定义评分可以为负
    best_cost = inf  # 同分时优先选择预计用时较短的任务
    for task in tasks:
        if not isinstance(task, Task):
            raise TypeError("tasks must contain Task instances")
        if not task.enabled:
            continue
        cost = task.duration + task.distance / speed  # 预计执行和行进的总秒数
        if cost > budget:
            continue
        if cost == 0:
            raise ValueError("Estimated task duration underflowed to zero")
        if score is None:
            value = task.reward / cost  # 默认比较每秒收益
            if not isfinite(value):
                raise ValueError("Task score must be finite")
        else:
            value = score(task, cost)  # 每个可行任务只调用一次评分函数
            if iscoroutine(value):
                value.close()
                raise TypeError("score must be synchronous")
            value = finite_number(value, "score")
        if value > best_score or (value == best_score and cost < best_cost):
            best_event, best_score, best_cost = task.event, value, cost
    return best_event
