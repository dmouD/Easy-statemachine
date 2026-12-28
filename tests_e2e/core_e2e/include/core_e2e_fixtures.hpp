#pragma once

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/builder.hpp"
#include "easy_sm/core/hooks.hpp"
#include "easy_sm/core/logger.hpp"
#include "easy_sm/core/state.hpp"
#include "easy_sm/core/task_registry.hpp"
#include "easy_sm/core/types.hpp"

namespace easy_sm_e2e {

// 本机有 Graphviz 时通过标准输入校验 DOT，避免依赖固定临时目录
inline void checkDotSyntax(const std::string& graph) {
#ifdef _WIN32
  if (std::system("where dot >NUL 2>&1") != 0) {
    return;
  }
  // Windows 下使用二进制管道原样写入图文本
  auto* pipe = _popen("dot -Tsvg >NUL", "wb");
#else
  if (std::system("command -v dot >/dev/null 2>&1") != 0) {
    return;
  }
  // 在类 Unix 系统中将渲染结果写入空设备
  auto* pipe = popen("dot -Tsvg >/dev/null", "w");
#endif
  ASSERT_NE(pipe, nullptr);
  EXPECT_EQ(std::fwrite(graph.data(), 1, graph.size(), pipe), graph.size());
#ifdef _WIN32
  EXPECT_EQ(_pclose(pipe), 0);
#else
  EXPECT_EQ(pclose(pipe), 0);
#endif
}

// 用于捕获日志输出的测试日志器类
class CapturingLogger : public easy_sm::core::ILogger {
 public:
  // 记录调试级别日志消息
  void debug(const std::string& msg) override { append("DEBUG", msg); }

  // 记录常规信息级别日志消息
  void info(const std::string& msg) override { append("INFO", msg); }

  // 记录警告级别日志消息
  void warn(const std::string& msg) override { append("WARN", msg); }

  // 记录错误级别日志消息
  void error(const std::string& msg) override { append("ERROR", msg); }

  // 获取所有捕获的日志条目副本
  std::vector<std::string> entries() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return entries_;
  }

 private:
  // 线程安全追加格式化日志条目
  void append(const std::string& level, const std::string& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    entries_.push_back("[" + level + "] " + msg);
  }

  // 保护日志条目的互斥锁
  mutable std::mutex mutex_;

  // 已捕获的日志消息列表
  std::vector<std::string> entries_;
};

// 记录所有生命周期与转移事件的状态机观测器
class RecordingObserver : public easy_sm::core::IStateMachineObserver {
 public:
  // 记录进入状态事件
  void onStateEnter(const easy_sm::core::StateId& state_id,
                    easy_sm::core::TimePoint) override {
    std::lock_guard<std::mutex> lock(mutex_);
    enters.push_back(state_id);
    timeline.push_back("enter:" + state_id);
  }

  // 记录退出状态事件
  void onStateExit(const easy_sm::core::StateId& state_id,
                   easy_sm::core::TimePoint) override {
    std::lock_guard<std::mutex> lock(mutex_);
    exits.push_back(state_id);
    timeline.push_back("exit:" + state_id);
  }

  // 记录成功状态转移事件
  void onTransition(const easy_sm::core::TransitionRecord& record) override {
    std::lock_guard<std::mutex> lock(mutex_);
    transitions.push_back(record);
    timeline.push_back("trans:" + record.from_leaf + "->" + record.to_leaf);
  }

  // 记录被拒绝的状态转移事件
  void onTransitionRejected(
      const easy_sm::core::TransitionRecord& record) override {
    std::lock_guard<std::mutex> lock(mutex_);
    rejected.push_back(record);
    timeline.push_back("reject:" + record.from_leaf + ":" + record.event_id);
  }

  // 记录开始协作式抢占事件
  void onPreemptStart(const easy_sm::core::StateId& from_id,
                      const easy_sm::core::StateId& target_id,
                      const std::string& reason) override {
    std::lock_guard<std::mutex> lock(mutex_);
    preempts.push_back(from_id + "->" + target_id + ":" + reason);
    timeline.push_back("preempt:" + from_id + "->" + target_id);
  }

  // 记录状态或抢占超时事件
  void onTimeout(const easy_sm::core::StateId& state_id,
                 easy_sm::core::Duration elapsed) override {
    std::lock_guard<std::mutex> lock(mutex_);
    timeouts.push_back(state_id);
    timeout_durations.push_back(elapsed);
    timeline.push_back("timeout:" + state_id);
  }

  // 记录运行时错误事件
  void onError(easy_sm::core::ErrorCode code,
               const std::string& msg) override {
    std::lock_guard<std::mutex> lock(mutex_);
    errors.push_back(std::make_pair(code, msg));
  }

  // 保护记录集合的互斥锁
  mutable std::mutex mutex_;

  // 按时间线记录的进入状态标识列表
  std::vector<easy_sm::core::StateId> enters;

  // 按时间线记录的退出状态标识列表
  std::vector<easy_sm::core::StateId> exits;

  // 记录的成功转移结构体列表
  std::vector<easy_sm::core::TransitionRecord> transitions;

  // 记录的被拒绝转移结构体列表
  std::vector<easy_sm::core::TransitionRecord> rejected;

  // 记录的抢占启动描述列表
  std::vector<std::string> preempts;

  // 记录的超时状态标识列表
  std::vector<easy_sm::core::StateId> timeouts;

  // 记录的超时持续时长列表
  std::vector<easy_sm::core::Duration> timeout_durations;

  // 记录的运行时错误码与描述列表
  std::vector<std::pair<easy_sm::core::ErrorCode, std::string> > errors;

  // 完整事件时间线记录列表
  std::vector<std::string> timeline;
};

// 可配置放行或拦截策略的测试拦截器
class ConfigurableInterceptor : public easy_sm::core::ITransitionInterceptor {
 public:
  // 构造函数，可指定固定决策或自定义裁决函数
  explicit ConfigurableInterceptor(
      std::function<easy_sm::core::InterceptDecision(
          const easy_sm::core::TransitionRule&,
          const easy_sm::core::StateContext&,
          const easy_sm::core::Event&)> fn)
      : fn_(std::move(fn)) {}

  // 执行前置拦截判断并累计调用次数
  easy_sm::core::InterceptDecision beforeTransition(
      const easy_sm::core::TransitionRule& rule,
      const easy_sm::core::StateContext& ctx,
      const easy_sm::core::Event& event) override {
    call_count.fetch_add(1);
    return fn_(rule, ctx, event);
  }

  // 拦截器被调用的累计次数
  std::atomic<int> call_count{0};

 private:
  // 内部保存的裁决回调函数
  std::function<easy_sm::core::InterceptDecision(
      const easy_sm::core::TransitionRule&,
      const easy_sm::core::StateContext&,
      const easy_sm::core::Event&)>
      fn_;
};

// 记录进入与退出次数及世代号的可观测测试状态
class TraceState : public easy_sm::core::StateBase {
 public:
  // 使用状态标识与共享日志列表指针构造测试状态
  TraceState(easy_sm::core::StateId id,
             std::shared_ptr<std::vector<std::string> > log_vec = nullptr)
      : StateBase(std::move(id)), log_vec_(std::move(log_vec)) {}

  // 进入状态时记录日志与执行世代号
  void onEnter(easy_sm::core::StateContext& ctx) override {
    ++enter_count;
    last_epoch = ctx.epoch();
    if (log_vec_) {
      log_vec_->push_back("onEnter:" + id());
    }
  }

  // 退出状态时记录日志
  void onExit(easy_sm::core::StateContext&) override {
    ++exit_count;
    if (log_vec_) {
      log_vec_->push_back("onExit:" + id());
    }
  }

  // 累计进入次数
  int enter_count{0};

  // 累计退出次数
  int exit_count{0};

  // 最近一次进入该状态时分配的执行世代号
  easy_sm::core::ExecutionEpoch last_epoch{0};

 private:
  // 可选的外部顺序日志向量指针
  std::shared_ptr<std::vector<std::string> > log_vec_;
};

// 支持通过初始化黑板读取速度参数的动态注册状态
class ParamTaskState : public easy_sm::core::StateBase {
 public:
  // 通过状态标识与初始化参数黑板构造状态
  ParamTaskState(const easy_sm::core::StateId& id,
                 const easy_sm::core::Blackboard& init_params)
      : StateBase(id),
        target_speed(init_params.getOr<double>("target_speed", 0.0)),
        mode(init_params.getOr<std::string>("mode", "default")) {}

  // 进入状态时将初始化参数写入根黑板以便外部断言
  void onEnter(easy_sm::core::StateContext& ctx) override {
    ctx.blackboard().setGlobal<double>(id() + ".target_speed", target_speed);
    ctx.blackboard().setGlobal<std::string>(id() + ".mode", mode);
  }

  // 从初始化黑板解析得到的目标速度参数
  double target_speed{0.0};

  // 从初始化黑板解析得到的运行模式参数
  std::string mode;
};

// 支持按指定状态配置异步清理与固定抢占策略的测试状态
class AsyncPreemptTestState : public easy_sm::core::StateBase {
 public:
  // 构造异步抢占测试状态并配置清理所需步数与失败行为
  AsyncPreemptTestState(easy_sm::core::StateId id,
                        int cleanup_ticks_needed = 2,
                        bool fail_cleanup = false,
                        bool allow_preempt = true)
      : StateBase(std::move(id)),
        cleanup_ticks_needed_(cleanup_ticks_needed),
        fail_cleanup_(fail_cleanup),
        allow_preempt_(allow_preempt) {}

  // 返回当前状态是否允许非强制策略抢占
  bool isPreemptable(const easy_sm::core::StateContext&) const override {
    return allow_preempt_;
  }

  // 进入状态时重置清理计数并注册取消回调
  void onEnter(easy_sm::core::StateContext& ctx) override {
    cleanup_ticks_done = 0;
    last_token = ctx.cancelToken();
    ctx.cancelToken().onCancel([this]() { cancel_cb_count.fetch_add(1); });
  }

  // 周期更新保持运行态
  easy_sm::core::UpdateResult onUpdate(easy_sm::core::StateContext&,
                                       easy_sm::core::Duration) override {
    return easy_sm::core::UpdateResult::Running;
  }

  // 收到抢占请求时记录原因并请求异步清理微阶段
  easy_sm::core::PreemptAck onPreemptRequested(
      easy_sm::core::StateContext&, const std::string& reason) override {
    preempt_reason = reason;
    ++preempt_requested_count;
    return easy_sm::core::PreemptAck::AsyncCleanup;
  }

  // 推进异步清理过程直到达到目标步数或返回失败
  easy_sm::core::PreemptCleanupStatus onPreemptUpdate(
      easy_sm::core::StateContext&, easy_sm::core::Duration) override {
    ++cleanup_ticks_done;
    if (fail_cleanup_) {
      return easy_sm::core::PreemptCleanupStatus::Failed;
    }
    if (cleanup_ticks_done >= cleanup_ticks_needed_) {
      return easy_sm::core::PreemptCleanupStatus::CleanedUp;
    }
    return easy_sm::core::PreemptCleanupStatus::InProgress;
  }

  // 记录退出状态次数
  void onExit(easy_sm::core::StateContext&) override { ++exit_count; }

  // 已执行的异步清理步数
  int cleanup_ticks_done{0};

  // 收到抢占请求的次数
  int preempt_requested_count{0};

  // 退出状态的次数
  int exit_count{0};

  // 最近一次触发取消回调的累计次数
  std::atomic<int> cancel_cb_count{0};

  // 最近一次收到的抢占原因文本
  std::string preempt_reason;

  // 最近一次进入状态时绑定的取消令牌
  easy_sm::core::CancelToken last_token;

 private:
  // 完成异步清理所需的步数阈值
  int cleanup_ticks_needed_;

  // 是否模拟异步清理失败
  bool fail_cleanup_;

  // 是否允许协作式抢占
  bool allow_preempt_;
};

// 基于简单行式配置文件的自定义配置加载器实现
class SimpleTextConfigLoader : public easy_sm::core::IConfigLoader {
 public:
  // 从配置文件解析状态与转移规则并装配到状态机构建器
  easy_sm::core::ErrorCode loadInto(
      const std::string& source_path,
      const easy_sm::core::TaskRegistry& registry,
      easy_sm::core::StateMachineBuilder& builder) const override {
    std::ifstream ifs(source_path.c_str());
    if (!ifs.is_open()) {
      return easy_sm::core::ErrorCode::InvalidArgument;
    }
    std::string line;
    while (std::getline(ifs, line)) {
      if (line.empty() || line[0] == '#') {
        continue;
      }
      std::istringstream iss(line);
      std::string kind;
      iss >> kind;
      if (kind == "composite") {
        std::string id;
        std::string initial_child;
        std::string history_str;
        std::string parent;
        iss >> id >> initial_child >> history_str >> parent;
        easy_sm::core::HistoryMode mode = easy_sm::core::HistoryMode::None;
        if (history_str == "Shallow") {
          mode = easy_sm::core::HistoryMode::Shallow;
        } else if (history_str == "Deep") {
          mode = easy_sm::core::HistoryMode::Deep;
        }
        if (parent.empty()) {
          parent = easy_sm::core::builtin::kRootStateId;
        }
        builder.addCompositeState(id, initial_child, mode, parent);
      } else if (kind == "state") {
        std::string id;
        std::string type_name;
        std::string parent;
        double speed = 0.0;
        iss >> id >> type_name >> parent >> speed;
        if (parent.empty()) {
          parent = easy_sm::core::builtin::kRootStateId;
        }
        std::shared_ptr<easy_sm::core::Blackboard> params =
            easy_sm::core::Blackboard::createRoot();
        params->set<double>("target_speed", speed);
        std::shared_ptr<easy_sm::core::IState> st =
            registry.instantiate(type_name, id, *params);
        if (!st) {
          return easy_sm::core::ErrorCode::StateNotFound;
        }
        builder.addState(st, parent);
      } else if (kind == "initial") {
        std::string init_id;
        iss >> init_id;
        builder.setInitialState(init_id);
      } else if (kind == "transition") {
        std::string from_id;
        std::string ev_id;
        std::string to_id;
        iss >> from_id >> ev_id >> to_id;
        builder.addTransition(from_id, ev_id, to_id);
      }
    }
    return easy_sm::core::ErrorCode::Ok;
  }
};

}  // 结束 easy_sm_e2e 命名空间
