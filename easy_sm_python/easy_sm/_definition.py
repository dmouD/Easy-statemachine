"""将字典、三元组和逐条注册的转移整理成同一份核心构建参数"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from typing import Any

from ._native import Engine

# 单条规则依次指定源状态、事件和目标状态
Edge = tuple[str, str, str]
# 允许使用嵌套字典或可迭代的三元组声明状态图
Transitions = Mapping[str, object] | Iterable[Edge | list[str]]


def _name(value: str, kind: str) -> str:
    """检查名称类型以及首尾空白，避免无意注册肉眼难辨的规则"""
    if not isinstance(value, str):
        raise TypeError(f"{kind} must be a string")
    if not value or value.strip() != value or "\x00" in value:
        raise ValueError(f"Invalid {kind}: {value!r}")
    return value


def event_name(event: str) -> str:
    """验证用户事件，保留配置关键字和核心内部命令的命名空间"""
    if _name(event, "event").startswith(("$", "__sm.")):
        raise ValueError(f"Reserved event: {event!r}")
    return event


def _segment(name: str) -> str:
    """验证一个状态名片段，斜杠只用来引用已定义的层次路径"""
    if _name(name, "state") in {"*", "root"} or "/" in name or name.startswith("$"):
        raise ValueError(f"Invalid state name: {name!r}")
    return name


class Definition:
    """只保存声明和处理相对名称，执行和历史记录均由核心负责"""

    def __init__(self, initial: str, transitions: Transitions | None):
        """收集全部声明后再解析目标，使同级状态可以前向引用"""
        self.initial = _segment(initial)  # 顶层初始状态
        self.nodes: dict[str, tuple[str, str, str]] = {}  # 父节点、初始子节点、历史模式
        self.edges: list[tuple[str, str, str, int]] = []  # 按声明顺序保留规则及守卫索引
        self._fallbacks: set[tuple[str, str]] = set()  # 无条件规则封闭同源同事件的匹配列表
        if isinstance(transitions, Mapping):
            # 暂存尚未解析相对目标的字典规则
            pending: list[Edge] = []
            self._collect(transitions, "", pending)
            self.add_state(initial)
            # 先补齐顶层目标，避免子状态引用外层目标时依赖字典顺序
            for source, _, target in pending:
                if "/" not in source and "/" not in target:
                    self.add_state(target)
            for source, event, target in pending:
                self.on(source, event, target)
        else:
            self.add_state(initial)
            if transitions is not None:
                if isinstance(transitions, (str, bytes)):
                    raise TypeError("Expected a mapping or an iterable of transitions")
                for rule in transitions:
                    if not isinstance(rule, (tuple, list)) or len(rule) != 3:
                        raise ValueError("Expected a (source, event, target) triple")
                    self.on(rule[0], rule[1], rule[2])

    def _collect(self, table: Mapping[str, Any], parent: str, pending: list[Edge]) -> None:
        """递归展开复合状态，同时保存每个层级的转移声明"""
        for name, rules in table.items():
            if not isinstance(rules, Mapping):
                raise TypeError(f"Expected a mapping of events for {name!r}")
            # 通配符只能位于顶层，其余状态逐级拼出唯一标识
            if name == "*" and not parent:
                source = "*"  # 全局事件源不需要登记为真实节点
            else:
                # 当前状态的完整名称作为本层转移的源
                source = f"{parent}/{_segment(name)}" if parent else _segment(name)
            if "$states" in rules:
                children = rules["$states"]  # 当前复合节点的直接子节点
                if source == "*" or not isinstance(children, Mapping) or not children:
                    raise ValueError(f"Invalid $states for {source!r}")
                child = rules.get("$initial")  # 必须明确指定直接初始子状态
                if not isinstance(child, str) or child not in children:
                    raise ValueError(f"{source!r} needs a valid $initial child")
                history = rules.get("$history", "none")  # 默认不保存历史
                if history not in ("none", "shallow", "deep"):
                    raise ValueError(f"Invalid $history for {source!r}")
                # 先登记复合节点，再将它作为下一级的父节点
                self.nodes[source] = (parent or "root", f"{source}/{child}", history)
                self._collect(children, source, pending)
            elif "$initial" in rules or "$history" in rules:
                raise ValueError(f"{source!r} needs $states")
            elif source != "*":
                self.nodes[source] = (parent or "root", "", "none")  # 叶子没有子状态
            for event, target in rules.items():
                if event not in ("$initial", "$history", "$states"):
                    pending.append((source, event_name(event), _name(target, "target")))

    def _resolve(self, source: str, target: str) -> str:
        """无斜杠的目标从同级向外层查找，完整路径从顶层查找"""
        scope = source.rpartition("/")[0]  # 当前查找范围的父状态
        if scope and "/" not in target:
            while scope:
                candidate = f"{scope}/{target}"  # 本层可能匹配的完整状态名
                if candidate in self.nodes:
                    return candidate
                scope = scope.rpartition("/")[0]  # 未命中则向外扩展一级范围
            if target not in self.nodes:
                raise ValueError(f"Unknown target {target!r} from {source!r}")
        return target

    def _validate_state(self, name: str) -> None:
        """检查完整路径已声明或可以作为顶层叶子节点补全"""
        if _name(name, "state") not in self.nodes:
            if "/" in name:
                raise ValueError(f"Unknown state path: {name!r}")
            _segment(name)

    def add_state(self, name: str) -> None:
        """自动补全顶层叶子节点，子状态必须在复合节点中声明"""
        self._validate_state(name)
        self.nodes.setdefault(name, ("root", "", "none"))

    def check_target(self, name: str) -> None:
        """直接切换时要求目标已经存在，不能临时添加状态"""
        if _name(name, "target") not in self.nodes:
            raise ValueError(f"Unknown target state: {name!r}")

    def on(self, source: str, event: str, target: str, guard_index: int = -1) -> None:
        """同组条件按声明顺序匹配，最后可注册一条无条件回退规则"""
        key = (_name(source, "source"), event_name(event))  # 共享匹配顺序的规则组
        if key in self._fallbacks:
            raise ValueError(f"Duplicate transition for {source!r}, {event!r}")
        if source != "*":
            self._validate_state(source)
        # 两端全部验证通过后再写入节点，避免错误注册留下孤立状态
        target = self._resolve(source, _name(target, "target"))
        self.add_state(target)
        if source != "*":
            self.nodes.setdefault(source, ("root", "", "none"))
        self.edges.append((source, event, target, guard_index))
        if guard_index == -1:
            self._fallbacks.add(key)

    def build(self, capacity: int, masks: dict[str, int], trace_limit: int) -> Engine:
        """将有序状态和转移规格交给原生构建器校验及实例化"""
        # 每个状态的回调位标记只需在构建时计算一次
        nodes = [(name, *spec, masks.get(name, 0)) for name, spec in self.nodes.items()]
        return Engine(self.initial, nodes, self.edges, capacity, trace_limit)
