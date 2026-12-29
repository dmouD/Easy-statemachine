#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <chrono>
#include <cstddef>
#include <deque>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <easy_sm/core/blackboard.hpp>
#include <easy_sm/core/builder.hpp>
#include <easy_sm/core/visualizer.hpp>

namespace {
namespace py = pybind11;
namespace core = easy_sm::core;

// 状态声明依次包含完整名称、父状态、初始子状态、历史模式和回调位掩码
using Node = std::tuple<std::string, std::string, std::string, std::string, unsigned>;
// 一条转移依次包含源状态、事件、目标状态和守卫索引，负一表示无条件
using Edge = std::tuple<std::string, std::string, std::string, int>;
// 对外统一以秒表示时间
using Seconds = std::chrono::duration<double>;
// 记录从首次启动到本次判定的时间、源、目标、事件、是否接受、原因与源状态耗时
using TraceRow = std::tuple<double, std::string, std::string, std::string,
                            bool, std::string, double>;

// 仅启用跟踪时订阅核心通知，单次驱动结束后再将记录交给 Python
class TraceObserver final : public core::IStateMachineObserver {
 public:
  // 只保存历史时限制原生缓冲区，实时订阅时需交付本批所有记录
  explicit TraceObserver(std::ptrdiff_t limit) : limit_(limit) {}

  // 自顶向下进入，最后一次通知给出活跃叶子的起始时刻
  void onStateEnter(const core::StateId&, core::TimePoint now) override {
    if (!started_) {
      start_ = now;
      started_ = true;
    }
    entered_ = now;
  }

  // 成功转移和拒绝共用时间基准，保留同一批次内所有中间状态
  void onTransition(const core::TransitionRecord& record) override {
    if (limit_ > 0 && rows_.size() == static_cast<std::size_t>(limit_)) {
      rows_.pop_front();
    }
    rows_.emplace_back(Seconds(record.timestamp - start_).count(),
                       record.from_leaf, record.to_leaf, record.event_id,
                       record.accepted, record.reason,
                       Seconds(record.timestamp - entered_).count());
  }

  // 被拒绝的规则不会改变进入时间
  void onTransitionRejected(const core::TransitionRecord& record) override {
    onTransition(record);
  }

  // 一次性取出本批记录，不在原生层长期保留事件或用户对象
  py::object take() {
    if (rows_.empty()) return py::none();
    // 保留队列容器，仅释放已转换的记录
    py::object batch = py::cast(rows_);
    rows_.clear();
    return batch;
  }

 private:
  // 正值是最大保留量，负一表示本批需逐条通知
  const std::ptrdiff_t limit_;
  // 首次收到进入通知后确定整台机器的记录起点
  bool started_{false};
  // 跨停止与重新启动保留同一条时间轴
  core::TimePoint start_{};
  // 最后进入的叶子状态的起始时刻
  core::TimePoint entered_{};
  // 只在本次驱动内积累真实转移的元数据
  std::deque<TraceRow> rows_;
};

// 将核心错误码转换为 Python 可以捕获的异常
void checkResult(core::ErrorCode code) {
  if (code == core::ErrorCode::StateNotFound) {
    throw py::value_error("Unknown target state");
  }
  if (code != core::ErrorCode::Ok) {
    throw std::runtime_error(core::errorCodeToString(code));
  }
}

// 将声明中的历史模式映射到核心枚举
core::HistoryMode parseHistory(const std::string& mode) {
  if (mode == "deep") return core::HistoryMode::Deep;
  if (mode == "shallow") return core::HistoryMode::Shallow;
  if (mode == "none") return core::HistoryMode::None;
  throw py::value_error("Invalid history mode: " + mode);
}

// 事件黑板只持有参数索引对象，实际参数由 Python 持有以便回收循环引用
std::shared_ptr<core::Blackboard> makePayload(const py::object& ticket) {
  if (ticket.is_none()) return nullptr;
  // 由事件队列及当前转移共同管理索引的存活时间
  auto payload = core::Blackboard::createRoot();
  payload->set("params", ticket);
  return payload;
}

// 所有入口均保留解释器锁，核心在调用线程同步执行生命周期回调
class Engine {
 public:
  // 状态对象保存了所属引擎的地址，禁止移动构造
  Engine(Engine&&) = delete;
  // 禁止移动赋值导致已注册状态引用旧地址
  Engine& operator=(Engine&&) = delete;

  // 使用原有构建器校验并创建状态树，隐式根节点由核心管理
  Engine(const std::string& initial, const std::vector<Node>& nodes,
         const std::vector<Edge>& edges, std::size_t capacity, std::ptrdiff_t trace_limit)
      : capacity_(capacity) {
    // 当前实例的事件队列容量同时作为同步处理的单次上限
    core::StateMachineOptions options;
    options.max_event_queue_size = capacity_;
    // 将 Python 整理好的完整路径转交给核心
    core::StateMachineBuilder builder(options);
    for (const auto& node : nodes) {
      // 当前节点的完整路径
      const auto& name = std::get<0>(node);
      // 当前节点的直接父节点
      const auto& parent = std::get<1>(node);
      // 空初始子状态表示叶子节点
      const auto& child = std::get<2>(node);
      if (child.empty()) {
        builder.addState(std::make_shared<BoundState<core::StateBase>>(
                             *this, std::get<4>(node), name), parent);
      } else {
        builder.addState(std::make_shared<BoundState<core::CompositeState>>(
                             *this, std::get<4>(node), name, child, parseHistory(std::get<3>(node))),
                         parent);
      }
    }
    builder.setInitialState(initial);
    for (const auto& edge : edges) {
      // 仅保存整数索引，避免原生闭包持有引用机器的 Python 函数
      const int guard_index = std::get<3>(edge);
      // 无条件转移保留空函数，匹配时不用进入 Python
      core::GuardFn guard;
      if (guard_index >= 0) {
        guard = [this, guard_index](const core::StateContext& ctx,
                                     const core::Event& event) {
          return evaluateGuard(guard_index, ctx, event);
        };
      }
      builder.addTransition(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge),
                            std::move(guard));
    }
    machine_ = builder.build();
    if (!machine_) {
      // 仅在构建失败时再次校验以获取核心的详细诊断
      std::string message;
      builder.validate(&message);
      throw py::value_error(message);
    }
    if (trace_limit != 0) {
      observer_ = std::make_shared<TraceObserver>(trace_limit);
      machine_->addObserver(observer_);
    }
  }

  // 仅入队，允许从回调或其他 Python 线程调用
  void post(const std::string& event, const py::object& ticket) {
    checkResult(machine_->postEvent(core::Event::make(
        event, core::EventPriority::Normal, "python", makePayload(ticket))));
  }

  // 将任务切换交给核心的优先级队列和抢占协议
  void switchTask(const std::string& target, bool force, const py::object& ticket) {
    // 强制切换的优先级高于普通协作切换
    const auto policy = force ? core::PreemptPolicy::ForceImmediate
                              : core::PreemptPolicy::Graceful;
    checkResult(machine_->switchTask(target, policy, makePayload(ticket),
                                     force ? "force" : "switch"));
  }

  // 每次驱动只临时借用 Python 分发器，退出时断开引用并还原首个回调异常
  std::string drive(const std::string& operation, const py::function& callback) {
    if (callback_) throw std::runtime_error("Machine is already being driven");
    callback_ = callback;
    try {
      if (operation == "start") {
        checkResult(machine_->start());
      } else if (operation == "stop") {
        checkResult(machine_->stop());
      } else if (operation == "reset") {
        checkResult(machine_->reset());
      } else if (operation == "tick") {
        checkResult(machine_->tick());
      } else if (operation == "process") {
        machine_->processEvents(capacity_);
      } else {
        throw py::value_error("Unknown operation: " + operation);
      }
    } catch (...) {
      callback_ = py::handle();
      if (!error_) throw;
    }
    callback_ = py::handle();
    if (error_) std::rethrow_exception(std::exchange(error_, nullptr));
    // 处理和更新后直接返回叶子，避免从 Python 再次跨过绑定层查询
    return operation == "tick" || operation == "process" ? state() : std::string();
  }

  // 读取已发布的运行标志
  bool running() const { return machine_->isRunning(); }

  // 直接读取已发布的叶子，避免跨语言复制整条路径
  std::string state() const { return machine_->currentState(); }

  // 获取包含隐式根节点的活跃路径快照
  std::vector<std::string> path() const { return machine_->activeStatePath(); }

  // 持有解释器锁时一次读取当前状态、叶子驻留时间和候选事件
  py::tuple status() const {
    // 运行标志和路径均以最近发布的快照为准，避免进入和退出过程中混用新旧值
    const auto path = machine_->activeStatePath();
    return py::make_tuple(!path.empty(), path, Seconds(machine_->timeInState()).count(),
                          machine_->availableEvents());
  }

  // 仅由开启了观测的机器在驱动结束后调用
  py::object takeTrace() {
    return observer_ ? observer_->take() : py::none();
  }

  // 复用核心导出器生成带有当前活跃状态标记的状态图
  std::string graph(const std::string& format) const {
    if (format == "mermaid") return machine_->exportGraph(core::MermaidExporter());
    if (format == "dot") return machine_->exportGraph(core::DotExporter());
    throw py::value_error("format must be 'mermaid' or 'dot'");
  }

 private:
  // 保留叶子与复合状态的原生类型，统一转发生命周期回调
  template <typename Base>
  class BoundState final : public Base {
   public:
    // 由所属引擎持有该状态，基类参数由构建器传入
    template <typename... Args>
    BoundState(Engine& engine, unsigned mask, Args&&... args)
        : Base(std::forward<Args>(args)...), engine_(engine), mask_(mask) {}

    // 转发进入状态的事件和参数
    void onEnter(core::StateContext& ctx) override {
      if (mask_ & 1u) engine_.dispatch("enter", ctx);
    }

    // 更新回调返回的事件由分发器入队，避免直接递归切换
    core::UpdateResult onUpdate(core::StateContext& ctx, core::Duration dt) override {
      if (mask_ & 2u) engine_.dispatch("update", ctx, dt);
      return core::UpdateResult::Idle;
    }

    // 转发退出状态的事件和参数
    void onExit(core::StateContext& ctx) override {
      if (mask_ & 4u) engine_.dispatch("exit", ctx);
    }

   private:
    // 非拥有引用，核心引擎在分发器销毁前释放全部状态
    Engine& engine_;
    // 位值依次对应进入、更新、退出，未注册时跳过 Python 和快照封装
    const unsigned mask_;
  };

  // 在核心选择规则时评估守卫，保留父级冒泡与全局规则优先级
  bool evaluateGuard(int guard_index, const core::StateContext& ctx,
                     const core::Event& event) {
    if (!callback_ || error_) return false;
    try {
      // 参数索引与触发该规则的事件一致，每条守卫由 Python 独立创建参数快照
      const py::object ticket = event.payload
          ? event.payload->get<py::object>("params") : py::none();
      // 事件触发的守卫没有更新间隔，仅提供当前状态的驻留秒数
      return callback_(guard_index, ctx.stateId(), ctx.activeStatePath(), ctx.epoch(),
                       event.id, ticket, 0.0, Seconds(ctx.timeInState()).count())
          .cast<bool>();
    } catch (...) {
      // 核心会跳过拒绝转移的规则，异常时必须同时请求停机以阻止后续回退
      error_ = std::current_exception();
      machine_->stop();
      return false;
    }
  }

  // 仅向 Python 传递上下文快照，避免暴露栈上 StateContext 的地址
  void dispatch(const char* phase, core::StateContext& ctx,
                core::Duration dt = core::Duration::zero()) {
    // 析构时核心也会执行退出钩子，此时禁止重新进入 Python 用户代码
    if (!callback_ || error_) return;
    try {
      // 当前触发事件，启动和周期更新时没有触发事件
      const auto* event = ctx.triggerEvent();
      // 仅携带参数的外部事件具有索引
      const py::object ticket = event && event->payload
          ? event->payload->get<py::object>("params") : py::none();
      // 分发器按注册顺序返回更新产生的事件列表
      const py::object events = callback_(
          phase, ctx.stateId(), ctx.activeStatePath(), ctx.epoch(),
          event ? py::cast(event->id) : py::none(), ticket,
          Seconds(dt).count(), Seconds(ctx.timeInState()).count());
      if (!events.is_none()) {
        for (const auto& item : events) {
          // 由核心再次检查执行世代，避免向已切换的新状态误发旧结果
          if (!ctx.postEventIfCurrent(ctx.epoch(), item.cast<std::string>())) {
            throw std::runtime_error("QueueFull");
          }
        }
      }
    } catch (...) {
      // 核心会捕获用户异常，故在此保存原始异常并请求在安全边界停止
      error_ = std::current_exception();
      machine_->stop();
    }
  }

  // 单次同步处理的最大事件数，防止循环事件使调用永不返回
  std::size_t capacity_;
  // 仅在 drive 调用期间有效的借用引用
  py::handle callback_;
  // 等待返回到 Python 调用方的首个异常
  std::exception_ptr error_;
  // 观测按需启用，不订阅时不分配记录缓存
  std::shared_ptr<TraceObserver> observer_;
  // 保持最后声明，确保析构时回调控制字段仍然有效
  std::unique_ptr<core::StateMachine> machine_;
};
}  // 结束绑定层内部命名空间

// 仅公开 Python 接口层所需的原生操作
PYBIND11_MODULE(_native, module) {
  py::class_<Engine>(module, "Engine")
      .def(py::init<const std::string&, const std::vector<Node>&,
                    const std::vector<Edge>&, std::size_t, std::ptrdiff_t>())
      .def("post", &Engine::post)
      .def("switch_task", &Engine::switchTask)
      .def("drive", &Engine::drive)
      .def_property_readonly("running", &Engine::running)
      .def_property_readonly("state", &Engine::state)
      .def_property_readonly("path", &Engine::path)
      .def("status", &Engine::status)
      .def("take_trace", &Engine::takeTrace)
      .def("graph", &Engine::graph);
}
