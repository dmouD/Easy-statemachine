"""在同一解释器、编译器与机器上比较安装包的常用操作，计时不含建图和启动"""

import argparse
import json
import statistics
import timeit
from collections.abc import Callable

from easy_sm import Machine


def scenarios(features: bool) -> dict[str, Callable[[], object]]:
    """构造恒定工作量的场景，避免两次测量进入不同的状态路径"""
    flat = Machine("idle", {"idle": {"again": "idle"}})  # 无回调的叶子自转移
    active = Machine("run")  # 只有一条更新回调
    active.update("run")(lambda ctx: None)
    simple = Machine("run")  # 不读取快照的零参数更新回调
    simple.update("run")(lambda: None)
    # 两层复合节点和一个叶子，用来测量路径相关开销
    tree = Machine(
        "task",
        {
            "task": {
                "$initial": "step",
                "$states": {
                    "step": {"$initial": "move", "$states": {"move": {}}},
                },
            }
        },
    )
    for machine in (flat, active, tree, simple):
        machine.start()

    def batch() -> None:
        """批量投递和消费普通事件，单次测量包含三十二条事件"""
        for _ in range(32):
            flat.post("unused")
        flat.process_events()

    # 同时兼容上一版的基本测量场景
    cases: dict[str, Callable[[], object]] = {
        "state_nested": lambda: tree.state,
        "tick": flat.tick,
        "tick_nested": tree.tick,
        "tick_callback": active.tick,
        "tick_no_args": simple.tick,
        "send_unmatched": lambda: tree.send("unused"),
        "send_transition": lambda: flat.send("again"),
        "send_params": lambda: flat.send("again", target="A"),
        "post_process_32": batch,
    }
    if features:
        traced = Machine("idle", {"idle": {"again": "idle"}}, trace_capacity=128)  # 记录开启
        guarded = Machine("idle")  # 守卫一次通过的自转移
        guarded.on("idle", "again", "idle", guard=lambda ctx: True)
        traced.start()
        guarded.start()
        cases["send_trace"] = lambda: traced.send("again")
        cases["send_guard"] = lambda: guarded.send("again")
    return cases


def main() -> None:
    """预热后输出各场景每次操作的中位耗时，单位为纳秒"""
    parser = argparse.ArgumentParser(description=__doc__)  # 命令行参数
    parser.add_argument("--number", type=int, default=10_000)
    parser.add_argument("--repeat", type=int, default=7)
    parser.add_argument("--features", action="store_true", help="测量 0.2.0 的条件转移和记录开销")
    options = parser.parse_args()  # 每轮操作数与重复轮数
    if min(options.number, options.repeat) < 1:
        parser.error("--number and --repeat must be positive")
    results = {}  # 场景名到每次操作中位耗时的映射
    for name, operation in scenarios(options.features).items():
        timer = timeit.Timer(operation)  # 只计入指定操作
        timer.timeit(number=min(500, options.number))
        samples = timer.repeat(repeat=options.repeat, number=options.number)  # 各轮总秒数
        results[name] = round(statistics.median(samples) * 1e9 / options.number, 1)
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
