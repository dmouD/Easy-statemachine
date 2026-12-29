"""用模拟巡检演示任务选择、后台重试、条件转移和离线回放"""

import asyncio
import time
from pathlib import Path
from tempfile import TemporaryDirectory

from easy_sm import ActionContext, Machine, Task, Transition, choose_task, replay_trace


def main() -> None:
    """优先检查时间预算内的目标，只有识别结果可信时才确认完成"""
    # 预留返程时间后，远处目标超出本轮预算
    tasks = (
        Task("near", duration=2, distance=3, reward=5),
        Task("far", duration=4, distance=12, reward=20),
    )
    sm = Machine("plan", trace_capacity=32)  # 最多保留最近三十二条转移
    sm.on("plan", "near", "scan").on("plan", "far", "travel")
    sm.on("plan", "skip", "return")
    sm.on("scan", "failed", "return").on("scan", "expired", "return")
    sm.timeout("scan", 8, "expired")

    @sm.update("plan")
    def plan() -> str:
        """选择下一步事件，预算不足时直接返程"""
        return choose_task(tasks, remaining=12, speed=1, reserve=3) or "skip"

    @sm.action("scan", success="seen", timeout=3, retries=1, retry_delay=0.01)
    async def scan(ctx: ActionContext) -> float:
        """第一次模拟丢帧，第二次返回识别置信度"""
        await asyncio.sleep(0.01)
        if ctx.attempt == 1:
            raise TimeoutError("模拟相机丢帧")
        return 0.96

    def confident() -> bool:
        """只允许本次已经结算并通过阈值检查的结果进入完成状态"""
        result = sm.action_result("scan")  # 驱动线程读取工作线程交回的结果
        return result is not None and result.ok and result.value >= 0.9

    sm.on("scan", "seen", "done", guard=confident)
    sm.on("scan", "seen", "return")

    @sm.observe
    def report(record: Transition) -> None:
        """按实际转移顺序打印每次决策"""
        print(record.source, record.event, record.state)

    try:
        while sm.tick() in ("plan", "scan"):
            time.sleep(0.005)
        result = sm.action_result("scan")  # 最后一次尝试的结果
        print("尝试次数", result.attempt if result else 0)
        print("最终状态", sm.status().state)
    finally:
        sm.stop()

    with TemporaryDirectory() as folder:
        path = Path(folder) / "mission.jsonl"  # 示例结束时自动清理日志
        sm.save_trace(path)
        print("回放", [record.state for record in replay_trace(path)])


if __name__ == "__main__":
    main()
