#include <iostream>

#include <easy_sm/core/builder.hpp>

// 构建两状态示例，通过事件驱动完成一次切换
int main() {
  using easy_sm::core::ErrorCode;

  // 注册空闲、运行两个状态以及启动事件对应的转移
  easy_sm::core::StateMachineBuilder builder;
  builder.addLambdaState("idle", nullptr)
      .addLambdaState("running", nullptr)
      .setInitialState("idle")
      .addTransition("idle", "start", "running");

  // 构建并启动状态机，启动后才可投递事件
  auto machine = builder.build();
  if (!machine || machine->start() != ErrorCode::Ok) {
    std::cerr << "Failed to start the state machine\n";
    return 1;
  }

  // 投递仅负责入队，由当前线程调用 processEvents 执行转移
  const auto before = machine->currentLeafState();
  if (machine->postEvent("start") != ErrorCode::Ok) {
    std::cerr << "Failed to enqueue the start event\n";
    return 1;
  }
  machine->processEvents();
  // 获取执行转移后的叶子状态并核对结果
  const auto after = machine->currentLeafState();
  std::cout << before << " -> " << after << '\n';
  if (machine->stop() != ErrorCode::Ok) {
    return 1;
  }
  return before == "idle" && after == "running" ? 0 : 1;
}
