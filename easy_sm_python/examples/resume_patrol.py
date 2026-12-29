"""对比三种历史模式下，机器人回充后继续执行的巡检步骤"""

from easy_sm import Context, Machine


def create_robot(history: str) -> Machine:
    """为一次实验创建独立的巡检状态机"""
    # 外层负责移动和检查，内层负责拍照和复核
    rules = {
        "idle": {"start": "patrol"},
        "patrol": {
            "$initial": "moving",
            "$history": history,
            "$states": {
                "moving": {"arrived": "inspecting"},
                "inspecting": {
                    "$initial": "capture",
                    "$states": {
                        "capture": {"captured": "review"},
                        "review": {},
                    },
                },
            },
            "low": "charging",
        },
        "charging": {"full": "patrol"},
    }
    robot = Machine("idle", rules)  # 初始状态为待命
    robot.data["battery"] = 85  # 当前电量百分比

    @robot.enter("patrol")
    def remember_target(ctx: Context) -> None:
        """首次出发时记录目标，回充后沿用原目标"""
        if "target" in ctx.params:
            ctx.data["target"] = ctx.params["target"]  # 保存本次巡检的目标

    @robot.update("patrol")
    def check_battery(ctx: Context) -> str | None:
        """在所有巡检阶段共用一条低电量判断"""
        if ctx.data["battery"] < 20:
            return "low"
        return None

    return robot


def main() -> None:
    """让三台机器在同一阶段中断，比较充电结束后的状态"""
    for mode in ("none", "shallow", "deep"):
        robot = create_robot(mode)  # 本轮只改变历史模式
        robot.send("start", target="A点")
        robot.send("arrived")
        robot.send("captured")
        assert robot.state == "patrol/inspecting/review"

        robot.data["battery"] = 12  # 模拟复核时电量不足
        robot.tick()
        assert robot.state == "charging"

        robot.data["battery"] = 100  # 模拟充电完成
        robot.send("full")
        print(mode, robot.data["target"], robot.state)
        robot.stop()


if __name__ == "__main__":
    main()
