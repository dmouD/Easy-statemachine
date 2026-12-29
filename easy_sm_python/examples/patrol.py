"""混用字典、逐条注册和装饰器，演示巡检、回充、恢复和急停"""

from easy_sm import Context, Machine


def create_robot() -> Machine:
    """创建带有深历史的巡检状态机，在首次驱动前装配回调"""
    # 任务图在复合巡检状态下保存行进和检查两个阶段
    robot = Machine(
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
        },
    )
    robot.on("*", "emergency", "estop")
    robot.data["battery"] = 85  # 模拟百分比电量

    @robot.enter("patrol/moving")
    def move(ctx: Context) -> None:
        """把启动事件的目标保留在共享数据中"""
        if "target" in ctx.params:
            ctx.data["target"] = ctx.params["target"]  # 供回充后的任务继续使用

    @robot.update("patrol")
    def check_battery(ctx: Context) -> str | None:
        """任意巡检子状态电量不足时发送回充事件"""
        if ctx.data["battery"] < 20:
            return "low"
        return None

    @robot.enter("estop")
    def emergency_stop() -> None:
        """零参数回调也可以直接使用闭包"""
        robot.data["stopped"] = True  # 在共享数据中标记已停止

    return robot


def main() -> None:
    """模拟一次完整任务，检查从充电状态回到原巡检进度"""
    robot = create_robot()  # 独立的巡检实例
    print(robot.send("start", target="A点"))
    print(robot.send("arrived"))
    robot.data["battery"] = 12  # 模拟巡检时电量不足
    print(robot.tick())
    robot.data["battery"] = 100  # 模拟充电完成
    print(robot.send("full"))
    assert robot.state == "patrol/inspecting"
    assert robot.data["target"] == "A点"
    print(robot.send("emergency"))
    assert robot.data["stopped"]
    robot.stop()


if __name__ == "__main__":
    main()
