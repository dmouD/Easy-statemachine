"""只读状态快照、转移观测和离线回放"""

from __future__ import annotations

import json
import logging
import math
import time
from collections import deque
from collections.abc import Callable, Iterator
from contextlib import suppress
from dataclasses import asdict, dataclass
from pathlib import Path

from ._native import Engine
from ._validation import check_synchronous, finite_number


@dataclass(frozen=True, slots=True)
class Status:
    """一次查询得到的状态信息，路径不含隐式根节点"""

    running: bool  # 是否正在运行
    path: tuple[str, ...]  # 从顶层到叶子的已发布路径
    elapsed: float  # 叶子状态已驻留的秒数
    events: tuple[str, ...]  # 当前路径的候选事件，不执行条件函数

    @property
    def state(self) -> str | None:
        """返回本次快照的叶子名称"""
        return self.path[-1] if self.path else None


@dataclass(frozen=True, slots=True)
class Transition:
    """核心选择规则时产生的转移记录，不持有用户参数或机器引用"""

    timestamp: float  # 距本机首次启动的秒数
    source: str  # 转移前的活跃叶子
    target: str  # 决定进入的叶子，条件全部拒绝时为空
    event: str  # 触发判定的事件
    accepted: bool  # 核心是否接受了转移
    reason: str  # 核心提供的补充原因，例如守卫拒绝
    elapsed: float  # 判定时在源叶子中停留的秒数

    @property
    def state(self) -> str:
        """回放时被拒绝的转移保留原来的状态"""
        return self.target if self.accepted else self.source


class Monitor:
    """仅在请求观测时分配有界缓冲区，订阅者在驱动线程上执行"""

    def __init__(self, capacity: int) -> None:
        """容量为零时仅分发通知"""
        self.records: deque[Transition] = deque(maxlen=capacity)  # 循环保留最近的转移
        self.listeners: list[Callable[[Transition], object]] = []  # 按注册顺序分发

    @property
    def limit(self) -> int:
        """只保留历史时原生层按容量截断，有订阅者则传递本批全部记录"""
        return -1 if self.listeners else self.records.maxlen or 0

    def collect(self, engine: Engine) -> None:
        """在本批核心操作完成后通知订阅者，记录每一步而非只比较首尾状态"""
        for row in engine.take_trace() or ():
            transition = Transition(*row)  # 当前转移的不可变记录
            self.records.append(transition)
            for listener in self.listeners:
                try:
                    result = listener(transition)  # 观测回调不参与控制决策
                    if result is not None:
                        check_synchronous(result)
                except Exception:
                    # 日志设备本身也可能出错，不能覆盖业务异常或截断同批通知
                    with suppress(Exception):
                        logging.getLogger(__name__).exception("Transition observer failed")


def save_trace(path: str | Path, records: tuple[Transition, ...]) -> None:
    """以 UTF-8 写入每行一条的 JSON 转移记录"""
    with Path(path).open("w", encoding="utf-8", newline="\n") as stream:
        stream.writelines(
            json.dumps(asdict(record), ensure_ascii=False, allow_nan=False) + "\n"
            for record in records
        )


def replay_trace(path: str | Path, *, speed: float | None = None) -> Iterator[Transition]:
    """按文件顺序读取转移，指定倍速时还原间隔，不执行任何机器回调"""
    if speed is not None:
        try:
            speed = finite_number(speed, "speed")
        except TypeError as error:
            raise ValueError("speed must be a positive finite number") from error
        if speed <= 0:
            raise ValueError("speed must be positive")
    previous = 0.0  # 用于校验时间轴的单调性
    origin = 0.0  # 文件中第一条记录的时间
    started = 0.0  # 以首条记录的读取时刻作为播放起点
    with Path(path).open(encoding="utf-8") as stream:
        for number, line in enumerate(stream, 1):
            try:
                record = Transition(**json.loads(line))  # 仅解析数据，不导入用户代码
                if (
                    type(record.accepted) is not bool
                    or not all(
                        isinstance(item, str)
                        for item in (record.source, record.target, record.event, record.reason)
                    )
                    or not record.event
                    or not record.source
                    or (record.accepted and not record.target)
                    or not all(
                        type(value) in (int, float) and math.isfinite(value) and value >= 0
                        for value in (record.timestamp, record.elapsed)
                    )
                    or record.timestamp < previous
                ):
                    raise ValueError("Invalid transition fields")
            except (TypeError, ValueError, OverflowError) as error:
                raise ValueError(f"Invalid transition at line {number}") from error
            if speed is not None:
                if number == 1:
                    origin, started = record.timestamp, time.monotonic()
                else:
                    # 使用首条记录的时刻抵消消费方处理日志所花的时间
                    try:
                        delay = (record.timestamp - origin) / speed - (time.monotonic() - started)
                        if delay > 0:
                            time.sleep(delay)
                    except (ValueError, OverflowError, OSError) as error:
                        raise ValueError(f"Invalid replay delay at line {number}") from error
            previous = record.timestamp  # 后续记录不得回退到更早的时刻
            yield record
