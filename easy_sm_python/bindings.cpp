#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <chrono>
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

// 状态声明依次包含完整名称、父状态、初始子状态和历史模式
using Node = std::tuple<std::string, std::string, std::string, std::string>;
// 一条转移依次包含源状态、事件和目标状态
using Edge = std::tuple<std::string, std::string, std::string>;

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
         const std::vector<Edge>& edges, std::size_t capacity)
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
                             *this, name), parent);
      } else {
        builder.addState(std::make_shared<BoundState<core::CompositeState>>(
                             *this, name, child, parseHistory(std::get<3>(node))),
                         parent);
      }
    }
    builder.setInitialState(initial);
    for (const auto& edge : edges) {
      builder.addTransition(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge));
    }
    machine_ = builder.build();
    if (!machine_) {
      // 仅在构建失败时再次校验以获取核心的详细诊断
      std::string message;
      builder.validate(&message);
      throw py::value_error(message);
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
    checkResult(machine_->switchTask(target, policy, makePayload(ticket)));
  }

  // 每次驱动只临时借用 Python 分发器，退出时断开引用并还原首个回调异常
  void drive(const std::string& operation, const py::function& callback) {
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
  }

  // 读取已发布的运行标志
  bool running() const { return machine_->isRunning(); }

  // 获取包含隐式根节点的活跃路径快照
  std::vector<std::string> path() const { return machine_->activeStatePath(); }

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
    BoundState(Engine& engine, Args&&... args)
        : Base(std::forward<Args>(args)...), engine_(engine) {}

    // 转发进入状态的事件和参数
    void onEnter(core::StateContext& ctx) override { engine_.dispatch("enter", ctx); }

    // 更新回调返回的事件由分发器入队，避免直接递归切换
    core::UpdateResult onUpdate(core::StateContext& ctx, core::Duration dt) override {
      engine_.dispatch("update", ctx, dt);
      return core::UpdateResult::Idle;
    }

    // 转发退出状态的事件和参数
    void onExit(core::StateContext& ctx) override { engine_.dispatch("exit", ctx); }

   private:
    // 非拥有引用，核心引擎在分发器销毁前释放全部状态
    Engine& engine_;
  };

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
      // Python 使用秒表示周期和已驻留时间
      using Seconds = std::chrono::duration<double>;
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
  // 保持最后声明，确保析构时回调控制字段仍然有效
  std::unique_ptr<core::StateMachine> machine_;
};
}  // 结束绑定层内部命名空间

// 仅公开 Python 接口层所需的原生操作
PYBIND11_MODULE(_native, module) {
  py::class_<Engine>(module, "Engine")
      .def(py::init<const std::string&, const std::vector<Node>&,
                    const std::vector<Edge>&, std::size_t>())
      .def("post", &Engine::post)
      .def("switch_task", &Engine::switchTask)
      .def("drive", &Engine::drive)
      .def_property_readonly("running", &Engine::running)
      .def_property_readonly("path", &Engine::path)
      .def("graph", &Engine::graph);
}
