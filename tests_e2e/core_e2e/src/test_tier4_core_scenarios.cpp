#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <future>
#include <memory>
#include <string>
#include <vector>

#include "core_e2e_fixtures.hpp"
#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/clock.hpp"
#include "easy_sm/core/hooks.hpp"
#include "easy_sm/core/lambda_state.hpp"
#include "easy_sm/core/logger.hpp"
#include "easy_sm/core/state.hpp"
#include "easy_sm/core/state_machine.hpp"
#include "easy_sm/core/task_registry.hpp"
#include "easy_sm/core/transition.hpp"
#include "easy_sm/core/types.hpp"
#include "easy_sm/core/visualizer.hpp"

namespace {

using namespace easy_sm::core;
using namespace easy_sm_e2e;

// 端到端纯 C++14 嵌入式控制器任务场景（用例 E2E-T4-04）
TEST(Tier4_CoreScenarios, E2E_T4_04_PureCpp14EmbeddedMissionController) {
  // 模拟时钟实例
  std::shared_ptr<MockClock> clock = std::make_shared<MockClock>();
  // 捕获日志器实例
  std::shared_ptr<CapturingLogger> logger = std::make_shared<CapturingLogger>();
  // 共享根黑板实例
  std::shared_ptr<Blackboard> root_bb = Blackboard::createRoot();
  // 黑板订阅计数
  std::atomic<int> check_sub_cnt{0};
  root_bb->subscribe("self_check_ok",
                     [&check_sub_cnt](const std::string&) {
                       check_sub_cnt.fetch_add(1);
                     });

  // 状态机配置选项
  StateMachineOptions opts;
  opts.name = "embedded_mcu_sm";
  opts.clock = clock;
  opts.logger = logger;
  opts.blackboard = root_bb;

  // 采样土壤状态需 2 步异步清理
  std::shared_ptr<AsyncPreemptTestState> sample_state =
      std::make_shared<AsyncPreemptTestState>("op/sample_soil", 2, false, true);

  // 状态机构建器实例
  StateMachineBuilder builder(opts);
  builder
      .addLambdaState("boot",
                      [](LambdaState& s) {
                        s.onUpdate([](StateContext& ctx, Duration) {
                          ctx.logger().info("Boot complete");
                          return UpdateResult::Succeeded;
                        });
                      })
      .addLambdaState("self_check",
                      [](LambdaState& s) {
                        s.onEnter([](StateContext& ctx) {
                          ctx.blackboard().setGlobal<bool>("self_check_ok", true);
                        });
                      })
      .addCompositeState("operational", "op/approach", HistoryMode::Deep)
      .addLambdaState("op/approach", [](LambdaState&) {}, "operational")
      .addState(sample_state, "operational")
      .addLambdaState("safe_mode", [](LambdaState&) {})
      .setInitialState("boot")
      .onDone("boot", "self_check")
      .addTransition("self_check", "ev.begin_ops", "operational",
                     [](const StateContext& ctx, const Event&) {
                       return ctx.blackboard().getOr<bool>("self_check_ok",
                                                           false);
                     })
      .addTransition("op/approach", "ev.arrived", "op/sample_soil")
      .addTransition("operational", "ev.thermal_warn", "safe_mode")
      .addTransition("safe_mode", "ev.thermal_ok", "operational");

  // 构建后的状态机实例
  std::unique_ptr<StateMachine> sm = builder.build();
  ASSERT_NE(sm, nullptr);
  ASSERT_EQ(sm->start(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "boot");

  // boot 自动流转到 self_check
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "self_check");
  EXPECT_EQ(check_sub_cnt.load(), 1);

  // 守卫通过后进入 operational/approach 再切入 op/sample_soil
  ASSERT_EQ(sm->postEvent("ev.begin_ops"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "op/approach");

  ASSERT_EQ(sm->postEvent("ev.arrived"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "op/sample_soil");

  // 温度告警中断进入 safe_mode（若当前状态请求异步清理则推进清理完成），温度恢复后依靠 Deep 历史直接回到 op/sample_soil
  ASSERT_EQ(sm->postEvent("ev.thermal_warn"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  while (sm->isPreempting()) {
    EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  }
  EXPECT_EQ(sm->currentLeafState(), "safe_mode");

  ASSERT_EQ(sm->postEvent("ev.thermal_ok"), ErrorCode::Ok);
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "op/sample_soil");

  // 使用 AsyncCleanup 优雅切换回 boot
  std::future<ErrorCode> sw_fut =
      sm->switchTaskAsync("boot", PreemptPolicy::Graceful, nullptr, "reboot");
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_TRUE(sm->isPreempting());
  EXPECT_EQ(sm->tick(), ErrorCode::Ok);
  EXPECT_FALSE(sm->isPreempting());
  EXPECT_EQ(sw_fut.get(), ErrorCode::Ok);
  EXPECT_EQ(sm->currentLeafState(), "boot");

  // 导出最终 Mermaid 拓扑
  const std::string mermaid = sm->exportGraph(MermaidExporter());
  EXPECT_NE(mermaid.find("stateDiagram-v2"), std::string::npos);
  EXPECT_NE(mermaid.find("op/sample_soil"), std::string::npos);
  EXPECT_FALSE(logger->entries().empty());
}

// 端到端数据驱动任务加载与拓扑校验场景（用例 E2E-T4-05）
TEST(Tier4_CoreScenarios, E2E_T4_05_DynamicRegistryConfigLoaderAndTopologyAudit) {
  // 自定义复合状态工厂类
  class CompositeFactory : public IStateFactory {
   public:
    // 根据参数黑板创建复合状态实例
    std::shared_ptr<IState> create(const StateId& id,
                                   const Blackboard& init_params) override {
      return std::make_shared<CompositeState>(
          id, init_params.getOr<std::string>("initial_child", ""),
          HistoryMode::Deep);
    }
  };

  // 任务注册表实例
  TaskRegistry registry;
  registry.registerStateType<ParamTaskState>("move");
  registry.registerStateType<ParamTaskState>("charge");
  registry.registerFactory("composite", std::make_shared<CompositeFactory>());

  // 写入合法任务配置 A
  const std::string valid_cfg = "/tmp/easy_sm_e2e_t4_05_valid.conf";
  {
    std::ofstream ofs(valid_cfg.c_str());
    ofs << "state standby move root 0.0\n"
        << "composite mission mission/nav Deep root\n"
        << "state mission/nav move mission 1.2\n"
        << "state dock charge root 0.5\n"
        << "initial standby\n"
        << "transition standby ev.deploy mission\n"
        << "transition mission ev.dock dock\n"
        << "transition dock ev.resume mission\n";
  }

  // 加载并校验配置 A
  SimpleTextConfigLoader loader;
  StateMachineBuilder builder_a;
  ASSERT_EQ(loader.loadInto(valid_cfg, registry, builder_a), ErrorCode::Ok);
  std::remove(valid_cfg.c_str());

  std::string err_a;
  ASSERT_EQ(builder_a.validate(&err_a), ErrorCode::Ok);
  std::unique_ptr<StateMachine> sm_a = builder_a.build();
  ASSERT_NE(sm_a, nullptr);
  ASSERT_EQ(sm_a->start(), ErrorCode::Ok);

  // 初始导出 Mermaid 与 DOT
  const std::string mermaid_init = sm_a->exportGraph(MermaidExporter());
  const std::string dot_init = sm_a->exportGraph(DotExporter());
  EXPECT_NE(mermaid_init.find("stateDiagram-v2"), std::string::npos);
  EXPECT_NE(mermaid_init.find("mission/nav"), std::string::npos);
  EXPECT_NE(dot_init.find("digraph"), std::string::npos);
  EXPECT_NE(dot_init.find("mission/nav"), std::string::npos);

  if (std::system("command -v dot >/dev/null 2>&1") == 0) {
    const std::string dot_file = "/tmp/easy_sm_e2e_t4_05.dot";
    {
      std::ofstream ofs(dot_file.c_str());
      ofs << dot_init;
    }
    const std::string cmd = "dot -Tsvg " + dot_file + " -o /dev/null";
    EXPECT_EQ(std::system(cmd.c_str()), 0);
    std::remove(dot_file.c_str());
  }

  // 运行态转移后再导出并校验参数
  ASSERT_EQ(sm_a->postEvent("ev.deploy"), ErrorCode::Ok);
  EXPECT_EQ(sm_a->tick(), ErrorCode::Ok);
  EXPECT_EQ(sm_a->currentLeafState(), "mission/nav");
  EXPECT_DOUBLE_EQ(sm_a->blackboard()->get<double>("mission/nav.target_speed"),
                   1.2);
  const std::string mermaid_active = sm_a->exportGraph(MermaidExporter());
  EXPECT_NE(mermaid_active.find("mission/nav"), std::string::npos);

  // 写入非法配置 B（包含缺失目标状态）
  const std::string invalid_cfg = "/tmp/easy_sm_e2e_t4_05_invalid.conf";
  {
    std::ofstream ofs(invalid_cfg.c_str());
    ofs << "state standby move root 0.0\n"
        << "initial standby\n"
        << "transition standby ev.go ghost_state\n";
  }

  StateMachineBuilder builder_b;
  ASSERT_EQ(loader.loadInto(invalid_cfg, registry, builder_b), ErrorCode::Ok);
  std::remove(invalid_cfg.c_str());
  std::string err_b;
  EXPECT_NE(builder_b.validate(&err_b), ErrorCode::Ok);
  EXPECT_EQ(builder_b.build(), nullptr);
}

}  // 结束匿名命名空间
