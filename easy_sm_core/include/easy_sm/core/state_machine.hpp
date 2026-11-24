#pragma once

#include <cstddef>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/clock.hpp"
#include "easy_sm/core/event.hpp"
#include "easy_sm/core/hooks.hpp"
#include "easy_sm/core/logger.hpp"
#include "easy_sm/core/state.hpp"
#include "easy_sm/core/transition.hpp"
#include "easy_sm/core/types.hpp"
#include "easy_sm/core/visualizer.hpp"

namespace easy_sm {
namespace core {

// 前向声明状态机流式装配器
class StateMachineBuilder;

// 状态机运行配置选项结构体
struct StateMachineOptions {
  // 状态机实例名称
  std::string name{"easy_sm"};

  // 有界事件队列最大容量
  std::size_t max_event_queue_size{256};

  // 是否允许通过 switchTask 直接跨状态切换任务
  bool allow_direct_task_switch{true};

  // 外部注入时钟接口指针（为空时默认使用 SteadyClock）
  std::shared_ptr<IClock> clock;

  // 外部注入日志接口指针（为空时默认使用 NullLogger）
  std::shared_ptr<ILogger> logger;

  // 外部传入的共享根黑板指针（为空时自动创建根黑板）
  std::shared_ptr<Blackboard> blackboard;

  // 事件入队时触发的可选异步唤醒回调函数
  std::function<void()> wakeup_callback;

  // 默认构造函数
  StateMachineOptions() = default;

  // 参数化构造函数，兼容 C++14 构造初始化
  explicit StateMachineOptions(
      std::string machine_name,
      std::size_t queue_size = 256,  // 有界事件队列最大容量
      bool allow_switch = true,  // 是否允许 switchTask 直接切换任务
      std::shared_ptr<IClock> clk = nullptr,
      std::shared_ptr<ILogger> log = nullptr,
      std::shared_ptr<Blackboard> bb = nullptr,
      std::function<void()> wakeup_cb = nullptr)
      : name(std::move(machine_name)),
        max_event_queue_size(queue_size),
        allow_direct_task_switch(allow_switch),
        clock(std::move(clk)),
        logger(std::move(log)),
        blackboard(std::move(bb)),
        wakeup_callback(std::move(wakeup_cb)) {}
};

// 线程安全的层次化状态机核心引擎类（遵循 Run-to-Completion 串行执行语义）
class StateMachine {
 public:
  // 事件入队唤醒回调函数类型
  using WakeupCallback = std::function<void()>;

  // 禁用拷贝构造函数
  StateMachine(const StateMachine&) = delete;

  // 禁用拷贝赋值运算符
  StateMachine& operator=(const StateMachine&) = delete;

  // 移动构造函数
  StateMachine(StateMachine&&) noexcept;

  // 移动赋值运算符
  StateMachine& operator=(StateMachine&&) noexcept;

  // 析构函数，自动安全停止状态机并注销上下文接收端
  ~StateMachine();

  // 启动状态机并沿初始状态链进入默认叶子状态
  ErrorCode start();

  // 停止状态机并自底向上退出当前所有活跃状态
  ErrorCode stop();

  // 停止并重置状态机运行态、事件队列、历史缓存与计时状态
  ErrorCode reset();

  // 查询状态机当前是否处于运行状态
  bool isRunning() const noexcept;

  // 查询状态机当前是否处于协作式抢占异步清理微阶段
  bool isPreempting() const noexcept;

  // 线程安全投递事件对象到有界优先级事件队列
  ErrorCode postEvent(const Event& event);

  // 线程安全按事件标识与优先级构造并投递事件
  ErrorCode postEvent(const EventId& event_id,
                      EventPriority prio = EventPriority::Normal);

  // 仅当指定执行世代号仍处于活跃状态栈时投递事件（防异步回调串扰）
  bool postEventIfCurrent(ExecutionEpoch epoch, const Event& event);

  // 仅当指定执行世代号仍处于活跃状态栈时按标识与优先级投递事件
  bool postEventIfCurrent(ExecutionEpoch epoch,
                          const EventId& event_id,
                          EventPriority prio = EventPriority::Normal);  // 事件调度优先级

  // 线程安全提交任务切换请求（非阻塞入队，在 tick 或 processEvents 中串行调度）
  ErrorCode switchTask(const StateId& target_state,
                       PreemptPolicy policy = PreemptPolicy::Graceful,
                       std::shared_ptr<Blackboard> task_params = nullptr,
                       const std::string& reason = "");

  // 线程安全提交异步任务切换请求并返回携带最终切换结果码的 future 回执
  std::future<ErrorCode> switchTaskAsync(
      const StateId& target_state,
      PreemptPolicy policy = PreemptPolicy::Graceful,
      std::shared_ptr<Blackboard> task_params = nullptr,
      const std::string& reason = "");

  // 混合驱动单步推进：先消费待处理事件，再执行周期更新与超时检测并处理新生成事件
  ErrorCode tick();

  // 纯事件驱动推进：消费并调度队列中至多 max_events 个事件
  std::size_t processEvents(std::size_t max_events = 64);

  // 注册或更新事件入队唤醒回调函数
  void setWakeupCallback(WakeupCallback cb);

  // 注册只读状态机观测钩子
  void addObserver(std::shared_ptr<IStateMachineObserver> observer);

  // 注销已注册的状态机观测钩子
  void removeObserver(const std::shared_ptr<IStateMachineObserver>& observer);

  // 注册状态转移前置拦截器
  void addInterceptor(std::shared_ptr<ITransitionInterceptor> interceptor);

  // 注销已注册的状态转移前置拦截器
  void removeInterceptor(
      const std::shared_ptr<ITransitionInterceptor>& interceptor);

  // 获取状态机实例名称
  const std::string& name() const noexcept;

  // 获取当前活跃叶子状态唯一标识（未运行或已停止时返回空字符串）
  StateId currentState() const;

  // 获取当前活跃叶子状态唯一标识（兼容别名）
  StateId currentLeafState() const;

  // 获取从根到当前叶子状态的完整活跃状态路径
  std::vector<StateId> activeStatePath() const;

  // 计算当前活跃叶子状态已驻留的持续时间
  Duration timeInState() const;

  // 获取状态机全局根黑板共享指针
  std::shared_ptr<Blackboard> blackboard() const;

  // 查询当前活跃状态链与全局规则可响应的事件标识列表
  std::vector<EventId> availableEvents() const;

  // 查询所有已注册状态唯一标识列表
  std::vector<StateId> registeredStates() const;

  // 导出状态机拓扑与当前活跃路径的可视化图文本
  std::string exportGraph(const IGraphExporter& exporter) const;

 private:
  // 允许装配器访问内部构建规格并构造状态机实例
  friend class StateMachineBuilder;

  // 装配器向状态机传递单个状态节点构建参数的内部结构体
  struct StateSpec {
    // 状态实现对象指针
    std::shared_ptr<IState> state;

    // 父状态唯一标识
    StateId parent{builtin::kRootStateId};

    // 状态运行时配置参数
    StateConfig config;
  };

  // 装配器向状态机传递完整拓扑蓝图的内部结构体
  struct BuildSpec {
    // 状态机运行配置选项
    StateMachineOptions options;

    // 顶层初始状态唯一标识
    StateId initial_state;

    // 按注册顺序排列的状态构建列表
    std::vector<StateSpec> states;

    // 按注册顺序排列的转移规则列表
    std::vector<TransitionRule> transitions;

    // 预注册的观测钩子列表
    std::vector<std::shared_ptr<IStateMachineObserver>> observers;

    // 预注册的前置拦截器列表
    std::vector<std::shared_ptr<ITransitionInterceptor>> interceptors;
  };

  // 内部实现类前向声明
  class Impl;

  // 由装配器通过已校验蓝图构造状态机实例
  explicit StateMachine(BuildSpec spec);

  // 指向内部核心引擎实现的独占指针
  std::unique_ptr<Impl> impl_;
};

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
