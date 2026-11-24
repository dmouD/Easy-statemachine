#include "easy_sm/core/state_machine.hpp"

#include <algorithm>
#include <atomic>
#include <deque>
#include <exception>
#include <mutex>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace easy_sm {
namespace core {

namespace {

// 优先级桶固定数量（对应 Low, Normal, High, Critical）
constexpr std::size_t priority_bucket_count = 4;

// 将事件优先级枚举值安全转换为桶索引（越界时回退到 Normal）
std::size_t toPriorityIndex(EventPriority prio) noexcept {
  const std::size_t idx = static_cast<std::size_t>(prio);
  if (idx >= priority_bucket_count) {
    return static_cast<std::size_t>(EventPriority::Normal);
  }
  return idx;
}

// 带幂等保护的异步任务切换回执结构体
struct PromiseReceipt {
  // 用于向调用方传递最终执行结果的标准 Promise 对象
  std::promise<ErrorCode> promise;

  // 保证 set_value 仅执行一次的原子标记
  std::atomic<bool> settled{false};

  // 析构时兜底结算尚未完成的回执，防止调用方遇到 broken_promise 异常
  ~PromiseReceipt() { settle(ErrorCode::NotStarted); }

  // 幂等地写入最终错误码，确保 future 永不重复设置或悬空
  void settle(ErrorCode code) {
    if (!settled.exchange(true, std::memory_order_acq_rel)) {
      promise.set_value(code);
    }
  }
};

// 队列内部调度元素结构体，统一承载普通事件与 switchTask 命令
struct QueuedItem {
  // 原始事件数据
  Event event;

  // 递增入队序号，用于同优先级严格先进先出排序
  std::uint64_t seq{0};

  // 是否绑定了执行世代校验要求
  bool has_required_epoch{false};

  // 出队执行前必须匹配的活跃执行世代号
  ExecutionEpoch required_epoch{0};

  // 是否为 switchTask 直切命令
  bool is_switch_task{false};

  // switchTask 的目标状态唯一标识
  StateId target_state;

  // switchTask 的抢占策略
  PreemptPolicy preempt_policy{PreemptPolicy::Graceful};

  // switchTask 的原因说明
  std::string switch_reason;

  // 可选的异步任务切换回执指针
  std::shared_ptr<PromiseReceipt> receipt;
};

// 入队操作返回结果摘要，用于在释放队列锁后执行回执结算与唤醒回调
struct EnqueueOutcome {
  // 本次入队操作的错误码
  ErrorCode code{ErrorCode::Ok};

  // 是否因紧急事件挤掉了队列中低优先级旧事件
  bool evicted{false};

  // 被挤掉事件的标识名称
  EventId evicted_event_id;

  // 被挤掉事件可能携带的任务切换回执
  std::shared_ptr<PromiseReceipt> evicted_receipt;

  // 入队成功后需要无锁触发的唤醒回调副本
  StateMachine::WakeupCallback wakeup_cb;
};

// 线程安全有界优先级事件队列核心（兼任 IStateContextSink 接收端）
class EventQueueCore : public IStateContextSink {
 public:
  // 使用最大容量、时钟与初始唤醒回调构造事件队列核心
  EventQueueCore(std::size_t max_size,
                 std::shared_ptr<IClock> clock,
                 StateMachine::WakeupCallback wakeup_cb)
      : max_size_(std::max<std::size_t>(1, max_size)),
        clock_(std::move(clock)),
        wakeup_cb_(std::move(wakeup_cb)) {}

  // 通过上下文接口投递事件到优先级队列
  ErrorCode postEvent(const Event& event) override {
    // 若调用方未填时间戳则补全当前时钟时间点
    Event stamped = event;
    if (stamped.timestamp == TimePoint() && clock_) {
      stamped.timestamp = clock_->now();
    }
    QueuedItem item;
    item.event = std::move(stamped);
    return enqueueAndFinalize(std::move(item), true).code;
  }

  // 仅当指定执行世代号仍活跃时投递事件到队列（入队阶段第一重核验）
  bool postEventIfCurrent(ExecutionEpoch epoch, const Event& event) override {
    if (epoch == 0) {
      return false;
    }
    // 若调用方未填时间戳则补全当前时钟时间点
    Event stamped = event;
    if (stamped.timestamp == TimePoint() && clock_) {
      stamped.timestamp = clock_->now();
    }
    QueuedItem item;
    item.event = std::move(stamped);
    item.has_required_epoch = true;
    item.required_epoch = epoch;
    return enqueueAndFinalize(std::move(item), true).code == ErrorCode::Ok;
  }

  // 入队并在释放队列锁后结算回执与触发唤醒回调
  EnqueueOutcome enqueueAndFinalize(QueuedItem item, bool invoke_wakeup) {
    // 暂存本条目的切换回执，以便入队失败时无锁结算
    std::shared_ptr<PromiseReceipt> item_receipt = item.receipt;
    EnqueueOutcome outcome = enqueueLocked(std::move(item), invoke_wakeup);
    if (outcome.code != ErrorCode::Ok && item_receipt) {
      item_receipt->settle(outcome.code);
    }
    if (outcome.evicted_receipt) {
      outcome.evicted_receipt->settle(ErrorCode::QueueFull);
    }
    if (outcome.code == ErrorCode::Ok && outcome.wakeup_cb) {
      try {
        outcome.wakeup_cb();
      } catch (...) {
        // 忽略唤醒回调异常，避免破坏调用方线程
      }
    }
    return outcome;
  }

  // 尝试弹出当前最高优先级且最早入队的调度元素
  bool tryPopTop(bool critical_only, QueuedItem& out_item) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    // 允许扫描的最低优先级桶下标
    const std::size_t min_bucket =
        critical_only ? static_cast<std::size_t>(EventPriority::Critical) : 0;
    for (std::size_t i = priority_bucket_count; i > min_bucket; --i) {
      // 当前检查的优先级桶下标
      const std::size_t p = i - 1;
      if (!buckets_[p].empty()) {
        out_item = std::move(buckets_[p].front());
        buckets_[p].pop_front();
        --total_queued_;
        return true;
      }
    }
    return false;
  }

  // 设置队列运行标志
  void setRunning(bool running) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    running_ = running;
  }

  // 查询当前是否处于运行状态
  bool isRunning() const {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    return running_;
  }

  // 更新事件入队唤醒回调
  void setWakeupCallback(StateMachine::WakeupCallback cb) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    wakeup_cb_ = std::move(cb);
  }

  // 注册新进入状态的执行世代号到活跃集合
  void addActiveEpoch(ExecutionEpoch epoch) {
    if (epoch == 0) {
      return;
    }
    std::lock_guard<std::mutex> lock(queue_mutex_);
    active_epochs_.push_back(epoch);
  }

  // 从活跃集合中注销已退出状态的执行世代号
  void removeActiveEpoch(ExecutionEpoch epoch) {
    if (epoch == 0) {
      return;
    }
    std::lock_guard<std::mutex> lock(queue_mutex_);
    const std::vector<ExecutionEpoch>::iterator it =
        std::find(active_epochs_.begin(), active_epochs_.end(), epoch);
    if (it != active_epochs_.end()) {
      active_epochs_.erase(it);
    }
  }

  // 检查指定执行世代号当前是否仍处于活跃状态栈中（出队前第二重核验）
  bool isEpochActive(ExecutionEpoch epoch) const {
    if (epoch == 0) {
      return false;
    }
    std::lock_guard<std::mutex> lock(queue_mutex_);
    return isEpochActiveLocked(epoch);
  }

  // 清空队列与活跃世代集合，并收集队列内尚未结算的切换回执
  std::vector<std::shared_ptr<PromiseReceipt>> drainReceiptsAndClear(
      bool stop_queue,
      bool clear_wakeup) {
    std::vector<std::shared_ptr<PromiseReceipt>> pending_receipts;
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (stop_queue) {
      running_ = false;
    }
    if (clear_wakeup) {
      wakeup_cb_ = nullptr;
    }
    active_epochs_.clear();
    for (std::size_t p = 0; p < priority_bucket_count; ++p) {
      while (!buckets_[p].empty()) {
        if (buckets_[p].front().receipt) {
          pending_receipts.push_back(std::move(buckets_[p].front().receipt));
        }
        buckets_[p].pop_front();
      }
    }
    total_queued_ = 0;
    return pending_receipts;
  }

  // 取消并移除队列中早于指定序号的非 Critical switchTask 命令，在锁外结算为 PreemptRejected
  void drainStaleSwitchesBefore(std::uint64_t seq_cutoff) {
    // 收集被紧急事件或强切作废的旧任务切换回执
    std::vector<std::shared_ptr<PromiseReceipt>> stale_receipts;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      for (std::size_t p = 0;
           p < static_cast<std::size_t>(EventPriority::Critical); ++p) {
        std::deque<QueuedItem>& bucket = buckets_[p];
        std::deque<QueuedItem> kept;
        while (!bucket.empty()) {
          QueuedItem front = std::move(bucket.front());
          bucket.pop_front();
          if (front.is_switch_task && front.seq < seq_cutoff) {
            --total_queued_;
            if (front.receipt) {
              stale_receipts.push_back(std::move(front.receipt));
            }
          } else {
            kept.push_back(std::move(front));
          }
        }
        bucket = std::move(kept);
      }
    }
    for (std::size_t i = 0; i < stale_receipts.size(); ++i) {
      if (stale_receipts[i]) {
        stale_receipts[i]->settle(ErrorCode::PreemptRejected);
      }
    }
  }

  // 关闭队列并无锁结算全部残留回执
  void shutdown() {
    std::vector<std::shared_ptr<PromiseReceipt>> receipts =
        drainReceiptsAndClear(true, true);
    for (std::size_t i = 0; i < receipts.size(); ++i) {
      if (receipts[i]) {
        receipts[i]->settle(ErrorCode::NotStarted);
      }
    }
  }

 private:
  // 在持有 queue_mutex_ 情况下执行有界优先级入队与挤出逻辑
  EnqueueOutcome enqueueLocked(QueuedItem item, bool invoke_wakeup) {
    EnqueueOutcome outcome;
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (!running_) {
      outcome.code = ErrorCode::NotStarted;
      return outcome;
    }
    if (item.has_required_epoch && !isEpochActiveLocked(item.required_epoch)) {
      outcome.code = ErrorCode::TransitionRejected;
      return outcome;
    }

    // 映射为 0..3 的优先级桶索引
    const std::size_t prio_idx = toPriorityIndex(item.event.priority);
    if (total_queued_ >= max_size_) {
      if (prio_idx < static_cast<std::size_t>(EventPriority::Critical)) {
        outcome.code = ErrorCode::QueueFull;
        return outcome;
      }
      // Critical 事件永不丢弃，优先挤掉最低优先级桶中最早入队的事件
      for (std::size_t p = 0; p < static_cast<std::size_t>(EventPriority::Critical);
           ++p) {
        if (!buckets_[p].empty()) {
          outcome.evicted = true;
          outcome.evicted_event_id = buckets_[p].front().event.id;
          outcome.evicted_receipt = std::move(buckets_[p].front().receipt);
          buckets_[p].pop_front();
          --total_queued_;
          break;
        }
      }
    }

    item.seq = next_seq_++;
    buckets_[prio_idx].push_back(std::move(item));
    ++total_queued_;
    if (invoke_wakeup) {
      outcome.wakeup_cb = wakeup_cb_;
    }
    return outcome;
  }

  // 在已持有锁的情况下判断世代号是否活跃
  bool isEpochActiveLocked(ExecutionEpoch epoch) const {
    return std::find(active_epochs_.begin(), active_epochs_.end(), epoch) !=
           active_epochs_.end();
  }

  // 保护事件队列、活跃世代集合与唤醒回调的叶子互斥锁
  mutable std::mutex queue_mutex_;

  // 按 Low/Normal/High/Critical 分桶的双端队列数组
  std::deque<QueuedItem> buckets_[priority_bucket_count];

  // 当前队列总元素数量
  std::size_t total_queued_{0};

  // 单调递增入队序号生成器
  std::uint64_t next_seq_{1};

  // 队列最大容量上限
  std::size_t max_size_{256};

  // 队列运行标志
  bool running_{false};

  // 当前活跃状态对应的执行世代号列表
  std::vector<ExecutionEpoch> active_epochs_;

  // 时钟接口指针
  std::shared_ptr<IClock> clock_;

  // 事件入队后触发的唤醒回调
  StateMachine::WakeupCallback wakeup_cb_;
};

// 状态机内部编译后的状态节点结构体
struct StateNode {
  // 状态唯一标识
  StateId id;

  // 父状态唯一标识
  StateId parent{builtin::kRootStateId};

  // 用户注册的状态实现对象指针
  std::shared_ptr<IState> state;

  // 状态运行时配置参数
  StateConfig config;

  // 是否为复合状态
  bool is_composite{false};

  // 复合状态默认初始子状态标识
  StateId initial_child;

  // 复合状态历史恢复策略
  HistoryMode history_mode{HistoryMode::None};

  // 按优先级降序排列的以本状态为源的转移规则列表
  std::vector<TransitionRule> outgoing_rules;

  // 浅历史缓存：上次离开时处于的直接子状态标识
  StateId shallow_history;

  // 深历史缓存：上次离开时的后代状态路径后缀
  std::vector<StateId> deep_history;
};

// 运行时活跃状态帧结构体
struct ActiveFrame {
  // 状态唯一标识
  StateId state_id;

  // 进入该状态帧时分配的唯一执行世代号
  ExecutionEpoch epoch{0};

  // 本状态帧专属协作式取消源
  CancelSource cancel_source;

  // 本状态帧对应的局部黑板作用域
  std::shared_ptr<Blackboard> local_bb;

  // 进入本状态帧的时钟时间点
  TimePoint enter_time{};

  // 标记本帧驻留超时事件是否已触发过（避免重复触发）
  bool timeout_fired{false};

  // 使用状态信息与世代号构造活跃状态帧
  ActiveFrame(StateId id_val,
              ExecutionEpoch ep,
              std::shared_ptr<Blackboard> bb,
              TimePoint enter_ts)
      : state_id(std::move(id_val)),
        epoch(ep),
        cancel_source(ep),
        local_bb(std::move(bb)),
        enter_time(enter_ts) {}
};

// 两阶段协作式抢占异步清理微阶段上下文结构体
struct PendingPreempt {
  // 是否正处于异步抢占清理阶段
  bool active{false};

  // 抢占目标叶子状态或复合状态标识
  StateId target_state;

  // 抢占触发原因说明
  std::string reason;

  // 触发本次切换的事件对象
  Event trigger_event;

  // 是否携带待执行的显式转移规则
  bool has_rule{false};

  // 若由显式转移规则触发，保存对应规则副本
  TransitionRule rule;

  // 计算得到的最小公共祖先索引
  std::size_t lca_idx{0};

  // 仍在执行异步清理的活跃栈帧索引列表
  std::vector<std::size_t> cleanup_indices;

  // 进入异步抢占清理阶段的时间点
  TimePoint start_time{};

  // 允许的最大异步抢占宽限超时时长
  Duration max_timeout{Duration::zero()};

  // 关联的异步任务切换回执指针
  std::shared_ptr<PromiseReceipt> switch_promise;

  // 重置异步抢占状态为空闲
  void clear() {
    active = false;
    target_state.clear();
    reason.clear();
    trigger_event = Event();
    has_rule = false;
    rule = TransitionRule();
    lca_idx = 0;
    cleanup_indices.clear();
    start_time = TimePoint();
    max_timeout = Duration::zero();
    switch_promise.reset();
  }
};

}  // 结束匿名命名空间

// 状态机核心引擎 Pimpl 内部实现类
class StateMachine::Impl {
 public:
  // 根据已校验的构建蓝图初始化核心引擎实现
  explicit Impl(BuildSpec spec)
      : options_(std::move(spec.options)),
        initial_state_(std::move(spec.initial_state)),
        all_transitions_(std::move(spec.transitions)) {
    observers_ = std::move(spec.observers);
    interceptors_ = std::move(spec.interceptors);
    if (!options_.clock) {
      options_.clock = std::make_shared<SteadyClock>();
    }
    if (!options_.logger) {
      options_.logger = std::make_shared<NullLogger>();
    }
    if (!options_.blackboard) {
      options_.blackboard = Blackboard::createRoot();
    }

    clock_ = options_.clock;
    logger_ = options_.logger;
    root_blackboard_ = options_.blackboard;
    queue_core_ = std::make_shared<EventQueueCore>(
        options_.max_event_queue_size, clock_, options_.wakeup_callback);

    // 构建扁平状态节点哈希表并保留注册顺序
    nodes_.reserve(spec.states.size());
    registration_order_.reserve(spec.states.size());
    for (std::size_t i = 0; i < spec.states.size(); ++i) {
      StateSpec& st_spec = spec.states[i];
      StateNode node;
      node.id = st_spec.state->id();
      node.parent = st_spec.parent.empty() ? StateId(builtin::kRootStateId)
                                           : st_spec.parent;
      node.state = std::move(st_spec.state);
      node.config = st_spec.config;
      node.is_composite = node.state->isComposite();
      if (node.is_composite) {
        const CompositeState* comp =
            dynamic_cast<const CompositeState*>(node.state.get());
        if (comp != nullptr) {
          node.initial_child = comp->initialChild();
          node.history_mode = comp->historyMode();
        }
      }
      registration_order_.push_back(node.id);
      nodes_[node.id] = std::move(node);
    }

    // 分发并按优先级降序稳定排序转移规则
    for (std::size_t i = 0; i < all_transitions_.size(); ++i) {
      const TransitionRule& rule = all_transitions_[i];
      if (rule.from == "*") {
        global_rules_.push_back(rule);
      } else {
        std::unordered_map<StateId, StateNode>::iterator it =
            nodes_.find(rule.from);
        if (it != nodes_.end()) {
          it->second.outgoing_rules.push_back(rule);
        }
      }
    }

    // 规则排序比较器（优先级数值越大越靠前）
    auto rule_cmp = [](const TransitionRule& a, const TransitionRule& b) {
      return a.priority > b.priority;
    };
    std::stable_sort(global_rules_.begin(), global_rules_.end(), rule_cmp);
    for (std::unordered_map<StateId, StateNode>::iterator it = nodes_.begin();
         it != nodes_.end(); ++it) {
      std::stable_sort(it->second.outgoing_rules.begin(),
                       it->second.outgoing_rules.end(), rule_cmp);
    }
  }

  // 析构时确保引擎停止并注销队列接收端，避免异步回调悬空访问
  ~Impl() {
    stop();
    if (queue_core_) {
      queue_core_->shutdown();
    }
  }

  // 启动状态机并沿初始状态链进入默认叶子状态
  ErrorCode start() {
    // 收集启动期间因中止而需在锁外结算的异步任务回执
    std::vector<std::shared_ptr<PromiseReceipt>> receipts_to_settle;
    // 本次启动操作最终返回码
    ErrorCode result = ErrorCode::Ok;
    {
      std::lock_guard<std::recursive_mutex> lock(driver_mutex_);
      if (running_.load(std::memory_order_acquire)) {
        return ErrorCode::AlreadyStarted;
      }
      if (step_depth_ > 0) {
        logger_->warn(
            "Rejected reentrant start() while lifecycle step is active");
        return ErrorCode::InternalError;
      }

      // 保护整个启动阶段免受同步唤醒回调或进入回调重入破坏
      LifecycleStepGuard step_guard(this, &receipts_to_settle);

      const std::vector<StateId> entry_path = resolveEntryPath(initial_state_);
      if (entry_path.empty()) {
        notifyError(ErrorCode::StateNotFound,
                    "Failed to resolve initial entry path: " + initial_state_);
        result = ErrorCode::StateNotFound;
      } else {
        // 状态机启动时间戳
        const TimePoint now = clock_->now();
        last_tick_time_ = now;
        has_last_tick_ = true;
        last_update_result_ = UpdateResult::Idle;
        pending_preempt_.clear();
        is_preempting_.store(false, std::memory_order_release);

        running_.store(true, std::memory_order_release);
        queue_core_->setRunning(true);

        enterPathFrom(entry_path, 0, nullptr, now);
        if (!isStoppingOrStopped()) {
          publishSnapshot();
        }
      }
    }
    settleReceipts(receipts_to_settle, ErrorCode::NotStarted);
    return result;
  }

  // 停止状态机并自底向上退出所有活跃状态，结算挂起回执
  ErrorCode stop() {
    // 待在释放驱动锁后统一结算的异步任务切换回执
    std::vector<std::shared_ptr<PromiseReceipt>> pending_receipts;
    {
      std::lock_guard<std::recursive_mutex> lock(driver_mutex_);
      if (!running_.load(std::memory_order_acquire)) {
        return ErrorCode::NotStarted;
      }
      if (step_depth_ > 0) {
        running_.store(false, std::memory_order_release);
        is_preempting_.store(false, std::memory_order_release);
        queue_core_->setRunning(false);
        deferred_stop_ = true;
        return ErrorCode::Ok;
      }

      // 保护停止清理阶段免受退出回调重入 stop/reset/start 破坏
      LifecycleStepGuard step_guard(this, &pending_receipts);
      executeStopLocked(pending_receipts);
    }

    settleReceipts(pending_receipts, ErrorCode::NotStarted);
    return ErrorCode::Ok;
  }

  // 停止并重置运行态、队列、全部复合状态历史缓存与计时器
  ErrorCode reset() {
    // 待在释放驱动锁后统一结算的异步任务切换回执
    std::vector<std::shared_ptr<PromiseReceipt>> pending_receipts;
    {
      std::lock_guard<std::recursive_mutex> lock(driver_mutex_);
      if (step_depth_ > 0) {
        running_.store(false, std::memory_order_release);
        is_preempting_.store(false, std::memory_order_release);
        queue_core_->setRunning(false);
        deferred_reset_ = true;
        return ErrorCode::Ok;
      }

      // 保护重置清理阶段免受退出回调重入破坏
      LifecycleStepGuard step_guard(this, &pending_receipts);
      executeResetLocked(pending_receipts);
    }

    settleReceipts(pending_receipts, ErrorCode::NotStarted);
    return ErrorCode::Ok;
  }

  // 查询状态机当前是否处于运行状态
  bool isRunning() const noexcept {
    return running_.load(std::memory_order_acquire);
  }

  // 查询状态机当前是否处于异步抢占清理微阶段
  bool isPreempting() const noexcept {
    return is_preempting_.load(std::memory_order_acquire);
  }

  // 线程安全投递事件到队列并在满队时通知观测钩子
  ErrorCode postEvent(const Event& event) {
    // 补全未显式指定的时间戳
    Event stamped = event;
    if (stamped.timestamp == TimePoint()) {
      stamped.timestamp = clock_->now();
    }
    QueuedItem item;
    item.event = std::move(stamped);
    const EnqueueOutcome outcome =
        queue_core_->enqueueAndFinalize(std::move(item), true);
    if (outcome.evicted) {
      notifyError(ErrorCode::QueueFull,
                  "Evicted lower-priority event due to Critical event: " +
                      outcome.evicted_event_id);
    }
    if (outcome.code == ErrorCode::QueueFull) {
      notifyError(ErrorCode::QueueFull,
                  "Event queue full, rejected event: " + event.id);
    }
    return outcome.code;
  }

  // 仅当执行世代仍活跃时投递事件（第一重核验）
  bool postEventIfCurrent(ExecutionEpoch epoch, const Event& event) {
    if (epoch == 0) {
      return false;
    }
    Event stamped = event;
    if (stamped.timestamp == TimePoint()) {
      stamped.timestamp = clock_->now();
    }
    QueuedItem item;
    item.event = std::move(stamped);
    item.has_required_epoch = true;
    item.required_epoch = epoch;
    const EnqueueOutcome outcome =
        queue_core_->enqueueAndFinalize(std::move(item), true);
    if (outcome.evicted) {
      notifyError(ErrorCode::QueueFull,
                  "Evicted lower-priority event due to Critical event: " +
                      outcome.evicted_event_id);
    }
    if (outcome.code == ErrorCode::QueueFull) {
      notifyError(ErrorCode::QueueFull,
                  "Event queue full, rejected epoch event: " + event.id);
    }
    return outcome.code == ErrorCode::Ok;
  }

  // 提交同步或异步任务切换请求并入队
  ErrorCode enqueueSwitchTask(
      const StateId& target_state,
      PreemptPolicy policy,
      std::shared_ptr<Blackboard> task_params,
      const std::string& reason,
      std::shared_ptr<PromiseReceipt> receipt) {
    if (!running_.load(std::memory_order_acquire)) {
      if (receipt) {
        receipt->settle(ErrorCode::NotStarted);
      }
      return ErrorCode::NotStarted;
    }
    if (!options_.allow_direct_task_switch) {
      if (receipt) {
        receipt->settle(ErrorCode::TransitionRejected);
      }
      return ErrorCode::TransitionRejected;
    }
    if (target_state.empty() || target_state == builtin::kRootStateId ||
        nodes_.find(target_state) == nodes_.end()) {
      notifyError(ErrorCode::StateNotFound,
                  "switchTask target state not found: " + target_state);
      if (receipt) {
        receipt->settle(ErrorCode::StateNotFound);
      }
      return ErrorCode::StateNotFound;
    }
    if (policy == PreemptPolicy::RejectIfBusy &&
        is_preempting_.load(std::memory_order_acquire)) {
      if (receipt) {
        receipt->settle(ErrorCode::PreemptRejected);
      }
      return ErrorCode::PreemptRejected;
    }

    // 构造任务切换内部事件并挂载参数黑板
    Event switch_ev;
    switch_ev.id = builtin::kEventSwitchTask;
    switch_ev.priority = (policy == PreemptPolicy::ForceImmediate)
                             ? EventPriority::Critical
                             : EventPriority::High;
    switch_ev.source = "switch_task";
    switch_ev.payload = std::move(task_params);
    switch_ev.timestamp = clock_->now();

    QueuedItem item;
    item.event = std::move(switch_ev);
    item.is_switch_task = true;
    item.target_state = target_state;
    item.preempt_policy = policy;
    item.switch_reason = reason;
    item.receipt = std::move(receipt);

    const EnqueueOutcome outcome =
        queue_core_->enqueueAndFinalize(std::move(item), true);
    if (outcome.evicted) {
      notifyError(ErrorCode::QueueFull,
                  "Evicted lower-priority event due to ForceImmediate switch");
    }
    if (outcome.code == ErrorCode::QueueFull) {
      notifyError(ErrorCode::QueueFull,
                  "Event queue full, rejected switchTask to: " + target_state);
    }
    return outcome.code;
  }

  // 混合驱动单步推进
  ErrorCode tick() {
    // 收集步进期间因中止而需在锁外结算的异步任务回执
    std::vector<std::shared_ptr<PromiseReceipt>> receipts_to_settle;
    {
      std::lock_guard<std::recursive_mutex> lock(driver_mutex_);
      if (!running_.load(std::memory_order_acquire)) {
        return ErrorCode::NotStarted;
      }
      if (step_depth_ > 0) {
        return ErrorCode::Ok;
      }
      // 保护完整 tick 周期免受状态或观测器回调重入破坏
      LifecycleStepGuard step_guard(this, &receipts_to_settle);
      tickInternal();
    }
    settleReceipts(receipts_to_settle, ErrorCode::NotStarted);
    return ErrorCode::Ok;
  }

  // 纯事件驱动推进：消费至多 max_events 个事件
  std::size_t processEvents(std::size_t max_events) {
    // 实际处理的事件条目数量
    std::size_t processed = 0;
    // 收集调度期间因中止而需在锁外结算的异步任务回执
    std::vector<std::shared_ptr<PromiseReceipt>> receipts_to_settle;
    {
      std::lock_guard<std::recursive_mutex> lock(driver_mutex_);
      if (!running_.load(std::memory_order_acquire) || step_depth_ > 0) {
        return 0;
      }
      // 保护事件消费周期免受状态或观测器回调重入破坏
      LifecycleStepGuard step_guard(this, &receipts_to_settle);
      processed = processEventsInternal(max_events);
    }
    settleReceipts(receipts_to_settle, ErrorCode::NotStarted);
    return processed;
  }

  // 更新唤醒回调
  void setWakeupCallback(WakeupCallback cb) {
    queue_core_->setWakeupCallback(std::move(cb));
  }

  // 注册只读观测钩子
  void addObserver(std::shared_ptr<IStateMachineObserver> observer) {
    if (!observer) {
      return;
    }
    std::lock_guard<std::mutex> lock(hooks_mutex_);
    if (std::find(observers_.begin(), observers_.end(), observer) ==
        observers_.end()) {
      observers_.push_back(std::move(observer));
    }
  }

  // 注销只读观测钩子
  void removeObserver(const std::shared_ptr<IStateMachineObserver>& observer) {
    if (!observer) {
      return;
    }
    std::lock_guard<std::mutex> lock(hooks_mutex_);
    const std::vector<std::shared_ptr<IStateMachineObserver>>::iterator it =
        std::find(observers_.begin(), observers_.end(), observer);
    if (it != observers_.end()) {
      observers_.erase(it);
    }
  }

  // 注册前置转移拦截器
  void addInterceptor(std::shared_ptr<ITransitionInterceptor> interceptor) {
    if (!interceptor) {
      return;
    }
    std::lock_guard<std::mutex> lock(hooks_mutex_);
    if (std::find(interceptors_.begin(), interceptors_.end(), interceptor) ==
        interceptors_.end()) {
      interceptors_.push_back(std::move(interceptor));
    }
  }

  // 注销前置转移拦截器
  void removeInterceptor(
      const std::shared_ptr<ITransitionInterceptor>& interceptor) {
    if (!interceptor) {
      return;
    }
    std::lock_guard<std::mutex> lock(hooks_mutex_);
    const std::vector<std::shared_ptr<ITransitionInterceptor>>::iterator it =
        std::find(interceptors_.begin(), interceptors_.end(), interceptor);
    if (it != interceptors_.end()) {
      interceptors_.erase(it);
    }
  }

  // 获取状态机实例名称
  const std::string& name() const noexcept { return options_.name; }

  // 获取当前活跃叶子状态标识
  StateId currentLeafState() const {
    std::lock_guard<std::mutex> lock(query_mutex_);
    if (!published_running_ || published_active_path_.empty()) {
      return StateId();
    }
    return published_active_path_.back();
  }

  // 获取从根到当前叶子状态的完整活跃路径
  std::vector<StateId> activeStatePath() const {
    std::lock_guard<std::mutex> lock(query_mutex_);
    if (!published_running_ || published_active_path_.empty()) {
      return std::vector<StateId>();
    }
    std::vector<StateId> path;
    path.reserve(published_active_path_.size() + 1);
    path.push_back(builtin::kRootStateId);
    path.insert(path.end(), published_active_path_.begin(),
                published_active_path_.end());
    return path;
  }

  // 计算当前活跃叶子状态已驻留的时间长度
  Duration timeInState() const {
    bool has_time = false;
    // 当前叶子状态进入时间戳快照
    TimePoint enter_ts;
    {
      std::lock_guard<std::mutex> lock(query_mutex_);
      if (!published_running_ || !has_leaf_enter_time_) {
        return Duration::zero();
      }
      has_time = true;
      enter_ts = leaf_enter_time_;
    }
    if (!has_time) {
      return Duration::zero();
    }
    // 当前查询时刻时间点
    const TimePoint now = clock_->now();
    return (now >= enter_ts) ? (now - enter_ts) : Duration::zero();
  }

  // 获取全局根黑板指针
  std::shared_ptr<Blackboard> blackboard() const { return root_blackboard_; }

  // 查询当前活跃状态链与全局规则可响应的事件标识列表
  std::vector<EventId> availableEvents() const {
    std::vector<StateId> active_copy;
    {
      std::lock_guard<std::mutex> lock(query_mutex_);
      if (!published_running_) {
        return std::vector<EventId>();
      }
      active_copy = published_active_path_;
    }

    std::vector<EventId> result;
    std::unordered_set<EventId> seen;
    // 从叶子向顶层收集当前活跃链各节点挂载的出边事件
    for (std::size_t i = active_copy.size(); i > 0; --i) {
      const std::unordered_map<StateId, StateNode>::const_iterator node_it =
          nodes_.find(active_copy[i - 1]);
      if (node_it == nodes_.end()) {
        continue;
      }
      const std::vector<TransitionRule>& rules = node_it->second.outgoing_rules;
      for (std::size_t r = 0; r < rules.size(); ++r) {
        if (seen.insert(rules[r].event).second) {
          result.push_back(rules[r].event);
        }
      }
    }
    // 追加全局通配抢占事件
    for (std::size_t r = 0; r < global_rules_.size(); ++r) {
      if (seen.insert(global_rules_[r].event).second) {
        result.push_back(global_rules_[r].event);
      }
    }
    return result;
  }

  // 返回所有已注册非根状态唯一标识列表
  std::vector<StateId> registeredStates() const { return registration_order_; }

  // 生成状态机完整拓扑与活跃状态快照并调用可视化导出器
  std::string exportGraph(const IGraphExporter& exporter) const {
    std::vector<StateId> active_copy;
    // 状态机运行状态快照标志
    bool is_running_snap = false;
    {
      std::lock_guard<std::mutex> lock(query_mutex_);
      is_running_snap = published_running_;
      active_copy = published_active_path_;
    }

    std::unordered_set<StateId> active_set;
    if (is_running_snap) {
      for (std::size_t i = 0; i < active_copy.size(); ++i) {
        active_set.insert(active_copy[i]);
      }
    }

    GraphSnapshot snapshot;
    snapshot.machine_name = options_.name;
    snapshot.initial_state = initial_state_;
    if (is_running_snap && !active_copy.empty()) {
      snapshot.active_path.reserve(active_copy.size() + 1);
      snapshot.active_path.push_back(builtin::kRootStateId);
      snapshot.active_path.insert(snapshot.active_path.end(),
                                  active_copy.begin(), active_copy.end());
    }

    snapshot.states.reserve(registration_order_.size());
    for (std::size_t i = 0; i < registration_order_.size(); ++i) {
      const StateId& sid = registration_order_[i];
      const std::unordered_map<StateId, StateNode>::const_iterator node_it =
          nodes_.find(sid);
      if (node_it == nodes_.end()) {
        continue;
      }
      const StateNode& node = node_it->second;
      snapshot.states.push_back(GraphStateInfo(
          node.id, node.parent, node.is_composite, node.initial_child,
          node.history_mode, active_set.find(node.id) != active_set.end()));
    }

    snapshot.transitions.reserve(all_transitions_.size());
    for (std::size_t i = 0; i < all_transitions_.size(); ++i) {
      const TransitionRule& tr = all_transitions_[i];
      snapshot.transitions.push_back(GraphTransitionInfo(
          tr.from, tr.event, tr.to, tr.kind, tr.description));
    }

    return exporter.exportGraph(snapshot);
  }

 private:
  // 生命周期与步进重入守卫，在最外层步进退出时执行延迟 stop/reset 并收集待结算回执
  struct LifecycleStepGuard {
    // 所属状态机内部实现对象指针
    Impl* impl{nullptr};

    // 用于带出到 driver_mutex_ 锁外统一结算的回执列表指针
    std::vector<std::shared_ptr<PromiseReceipt>>* out_receipts{nullptr};

    // 构造守卫并递增步进嵌套深度
    LifecycleStepGuard(Impl* owner,
                       std::vector<std::shared_ptr<PromiseReceipt>>* receipts)
        : impl(owner), out_receipts(receipts) {
      ++impl->step_depth_;
    }

    // 禁用拷贝构造函数
    LifecycleStepGuard(const LifecycleStepGuard&) = delete;

    // 禁用拷贝赋值运算符
    LifecycleStepGuard& operator=(const LifecycleStepGuard&) = delete;

    // 析构守卫，仅在最外层步进退出前执行延迟生命周期操作并递减嵌套深度
    ~LifecycleStepGuard() {
      if (impl == nullptr) {
        return;
      }
      if (impl->step_depth_ == 1 && out_receipts != nullptr) {
        try {
          impl->flushDeferredLifecycleLocked(*out_receipts);
        } catch (...) {
          // 隔离析构收尾异常，防止触发 std::terminate
        }
        for (std::size_t i = 0; i < impl->deferred_receipts_.size(); ++i) {
          if (impl->deferred_receipts_[i]) {
            out_receipts->push_back(std::move(impl->deferred_receipts_[i]));
          }
        }
        impl->deferred_receipts_.clear();
      }
      if (impl->step_depth_ > 0) {
        --impl->step_depth_;
      }
    }
  };

  // 查询状态机是否已停止或存在待执行的延迟停止/重置请求（仅在持有 driver_mutex_ 时调用）
  bool isStoppingOrStopped() const noexcept {
    return !running_.load(std::memory_order_acquire) || deferred_stop_ ||
           deferred_reset_;
  }

  // 暂存因停止或重置中止的任务切换回执，待释放驱动锁后结算为 NotStarted
  void deferStopReceipt(std::shared_ptr<PromiseReceipt> receipt) {
    if (receipt) {
      deferred_receipts_.push_back(std::move(receipt));
    }
  }

  // 在未持有 driver_mutex_ 时批量结算异步任务切换回执
  static void settleReceipts(
      std::vector<std::shared_ptr<PromiseReceipt>>& receipts,
      ErrorCode code) {
    for (std::size_t i = 0; i < receipts.size(); ++i) {
      if (receipts[i]) {
        receipts[i]->settle(code);
      }
    }
    receipts.clear();
  }

  // 在持有 driver_mutex_ 且 step_depth_ == 1 时排空并执行全部延迟 stop/reset 请求
  void flushDeferredLifecycleLocked(
      std::vector<std::shared_ptr<PromiseReceipt>>& out_receipts) {
    while (deferred_stop_ || deferred_reset_) {
      // 本轮是否需要执行完整重置
      const bool do_reset = deferred_reset_;
      deferred_stop_ = false;
      deferred_reset_ = false;
      if (do_reset) {
        executeResetLocked(out_receipts);
      } else {
        executeStopLocked(out_receipts);
      }
    }
  }

  // 在持有 driver_mutex_ 且具备步进守卫保护下执行完整停止清理并收集挂起回执
  void executeStopLocked(
      std::vector<std::shared_ptr<PromiseReceipt>>& pending_receipts) {
    running_.store(false, std::memory_order_release);
    if (pending_preempt_.switch_promise) {
      pending_receipts.push_back(std::move(pending_preempt_.switch_promise));
    }
    pending_preempt_.clear();
    is_preempting_.store(false, std::memory_order_release);

    std::vector<std::shared_ptr<PromiseReceipt>> queued_receipts =
        queue_core_->drainReceiptsAndClear(true, false);
    for (std::size_t i = 0; i < queued_receipts.size(); ++i) {
      pending_receipts.push_back(std::move(queued_receipts[i]));
    }

    // 停止退出阶段时间戳
    const TimePoint now = clock_->now();
    exitStackDownTo(0, nullptr, now);
    has_last_tick_ = false;
    last_update_result_ = UpdateResult::Idle;
    publishSnapshot();
  }

  // 在持有 driver_mutex_ 且具备步进守卫保护下执行完整停止、历史清空与计时重置
  void executeResetLocked(
      std::vector<std::shared_ptr<PromiseReceipt>>& pending_receipts) {
    // 记录进入重置前是否处于运行状态，以决定是否退出残留活跃栈
    const bool was_running = running_.load(std::memory_order_acquire);
    running_.store(false, std::memory_order_release);
    if (pending_preempt_.switch_promise) {
      pending_receipts.push_back(std::move(pending_preempt_.switch_promise));
    }
    pending_preempt_.clear();
    is_preempting_.store(false, std::memory_order_release);

    std::vector<std::shared_ptr<PromiseReceipt>> queued_receipts =
        queue_core_->drainReceiptsAndClear(true, false);
    for (std::size_t i = 0; i < queued_receipts.size(); ++i) {
      pending_receipts.push_back(std::move(queued_receipts[i]));
    }

    if (was_running || !active_stack_.empty()) {
      // 重置退出阶段时间戳
      const TimePoint now = clock_->now();
      exitStackDownTo(0, nullptr, now);
    }

    for (std::unordered_map<StateId, StateNode>::iterator it = nodes_.begin();
         it != nodes_.end(); ++it) {
      it->second.shallow_history.clear();
      it->second.deep_history.clear();
    }
    has_last_tick_ = false;
    last_tick_time_ = TimePoint();
    last_update_result_ = UpdateResult::Idle;
    publishSnapshot();
  }

  // 在持有 driver_mutex_ 且已加步进守卫条件下执行单步混合驱动逻辑
  void tickInternal() {
    const TimePoint now = clock_->now();
    // 距离上次 tick 经过的时间步长
    Duration dt = Duration::zero();
    if (has_last_tick_ && now >= last_tick_time_) {
      dt = now - last_tick_time_;
    }
    last_tick_time_ = now;
    has_last_tick_ = true;

    // 步进开始前是否正处于异步抢占阶段
    const bool was_preempting = pending_preempt_.active;
    processEventsInternal(64);
    if (isStoppingOrStopped()) {
      return;
    }

    // 若原本处于异步抢占阶段且已被紧急事件强制覆盖，则本周期不再执行普通更新
    if (was_preempting && !pending_preempt_.active) {
      return;
    }

    if (pending_preempt_.active) {
      advancePendingPreempt(dt);
      return;
    }

    // 检查活跃状态驻留超时（从叶子向父状态检查，每个进入周期至多触发一次）
    for (std::size_t i = active_stack_.size(); i > 0; --i) {
      if (isStoppingOrStopped() || i > active_stack_.size()) {
        break;
      }
      ActiveFrame& frame = active_stack_[i - 1];
      const std::unordered_map<StateId, StateNode>::const_iterator node_it =
          nodes_.find(frame.state_id);
      if (node_it == nodes_.end()) {
        continue;
      }
      // 当前状态配置的驻留超时阈值
      const Duration timeout_cfg = node_it->second.config.timeout;
      if (timeout_cfg > Duration::zero() && !frame.timeout_fired &&
          now >= frame.enter_time) {
        // 当前状态已持续驻留的时长
        const Duration elapsed = now - frame.enter_time;
        if (elapsed >= timeout_cfg) {
          QueuedItem timeout_item;
          timeout_item.event = Event::make(builtin::kEventStateTimeout,
                                           EventPriority::Normal,
                                           "timeout:" + frame.state_id);
          timeout_item.event.timestamp = now;
          timeout_item.has_required_epoch = true;
          timeout_item.required_epoch = frame.epoch;
          // 捕获内部超时事件入队结果，队列满时不锁存标志以待下周期重试
          const EnqueueOutcome outcome =
              queue_core_->enqueueAndFinalize(std::move(timeout_item), false);
          if (outcome.code == ErrorCode::Ok) {
            frame.timeout_fired = true;
            notifyTimeout(frame.state_id, elapsed);
            if (isStoppingOrStopped()) {
              break;
            }
          } else if (outcome.code == ErrorCode::QueueFull) {
            notifyError(ErrorCode::QueueFull,
                        "Event queue full while enqueuing state timeout for '" +
                            frame.state_id + "'");
            if (isStoppingOrStopped()) {
              break;
            }
          }
        }
      }
    }
    if (isStoppingOrStopped()) {
      return;
    }

    // 自顶向下执行活跃状态周期更新回调
    UpdateResult overall_result = UpdateResult::Idle;
    bool posted_completion = false;
    // 当前活跃状态栈帧数快照
    const std::size_t stack_count = active_stack_.size();
    for (std::size_t i = 0; i < stack_count; ++i) {
      if (isStoppingOrStopped() || i >= active_stack_.size()) {
        break;
      }
      ActiveFrame& frame = active_stack_[i];
      const std::unordered_map<StateId, StateNode>::const_iterator node_it =
          nodes_.find(frame.state_id);
      if (node_it == nodes_.end()) {
        continue;
      }
      StateContext ctx = makeContext(frame, nullptr, buildPathWithRoot());
      UpdateResult res = UpdateResult::Idle;
      try {
        res = node_it->second.state->onUpdate(ctx, dt);
      } catch (const std::exception& ex) {
        logger_->error("Exception in onUpdate of '" + frame.state_id +
                       "': " + ex.what());
        notifyError(ErrorCode::InternalError, ex.what());
        res = UpdateResult::Failed;
      } catch (...) {
        logger_->error("Unknown exception in onUpdate of '" + frame.state_id +
                       "'");
        notifyError(ErrorCode::InternalError, "Unknown exception in onUpdate");
        res = UpdateResult::Failed;
      }
      if (isStoppingOrStopped()) {
        break;
      }

      if (res == UpdateResult::Running) {
        overall_result = UpdateResult::Running;
      } else if (res == UpdateResult::Succeeded && !posted_completion) {
        overall_result = UpdateResult::Succeeded;
        QueuedItem done_item;
        done_item.event = Event::make(builtin::kEventStateSucceeded,
                                      EventPriority::Normal,
                                      "state:" + frame.state_id);
        done_item.event.timestamp = now;
        done_item.has_required_epoch = true;
        done_item.required_epoch = frame.epoch;
        // 捕获内部成功事件入队结果，仅入队成功时置位完成标志
        const EnqueueOutcome outcome =
            queue_core_->enqueueAndFinalize(std::move(done_item), false);
        if (outcome.code == ErrorCode::Ok) {
          posted_completion = true;
        } else if (outcome.code == ErrorCode::QueueFull) {
          notifyError(
              ErrorCode::QueueFull,
              "Event queue full while enqueuing state succeeded for '" +
                  frame.state_id + "'");
          if (isStoppingOrStopped()) {
            break;
          }
        }
      } else if (res == UpdateResult::Failed && !posted_completion) {
        overall_result = UpdateResult::Failed;
        QueuedItem fail_item;
        fail_item.event = Event::make(builtin::kEventStateFailed,
                                      EventPriority::Normal,
                                      "state:" + frame.state_id);
        fail_item.event.timestamp = now;
        fail_item.has_required_epoch = true;
        fail_item.required_epoch = frame.epoch;
        // 捕获内部失败事件入队结果，仅入队成功时置位完成标志
        const EnqueueOutcome outcome =
            queue_core_->enqueueAndFinalize(std::move(fail_item), false);
        if (outcome.code == ErrorCode::Ok) {
          posted_completion = true;
        } else if (outcome.code == ErrorCode::QueueFull) {
          notifyError(ErrorCode::QueueFull,
                      "Event queue full while enqueuing state failed for '" +
                          frame.state_id + "'");
          if (isStoppingOrStopped()) {
            break;
          }
        }
      }
    }
    if (isStoppingOrStopped()) {
      return;
    }
    last_update_result_ = overall_result;

    // 立即调度更新周期内产生的完成、失败或超时事件
    processEventsInternal(64);
  }

  // 在持有 driver_mutex_ 时消费并调度至多 max_events 个队列元素
  std::size_t processEventsInternal(std::size_t max_events) {
    std::size_t processed = 0;
    while (processed < max_events && !isStoppingOrStopped()) {
      QueuedItem item;
      // 异步抢占期间仅弹出 Critical 优先级事件
      const bool critical_only = pending_preempt_.active;
      if (!queue_core_->tryPopTop(critical_only, item)) {
        break;
      }
      ++processed;

      // 出队前第二重核验：世代失效的异步回调事件静默丢弃
      if (item.has_required_epoch &&
          !queue_core_->isEpochActive(item.required_epoch)) {
        logger_->debug("Discarding stale-epoch event '" + item.event.id +
                       "' for epoch " + std::to_string(item.required_epoch));
        continue;
      }

      if (item.is_switch_task) {
        dispatchSwitchTask(std::move(item));
      } else {
        dispatchNormalEvent(item.event, item.seq);
      }
    }
    return processed;
  }

  // 调度执行 switchTask / switchTaskAsync 命令
  void dispatchSwitchTask(QueuedItem item) {
    if (isStoppingOrStopped()) {
      deferStopReceipt(std::move(item.receipt));
      return;
    }
    if (!options_.allow_direct_task_switch) {
      if (item.receipt) {
        item.receipt->settle(ErrorCode::TransitionRejected);
      }
      return;
    }

    // 触发任务切换时的当前叶子状态标识
    const StateId current_leaf =
        active_stack_.empty() ? StateId() : active_stack_.back().state_id;
    // 当前调度时间戳
    const TimePoint now = clock_->now();

    // 合成供拦截器检查的转移规则描述
    TransitionRule synth_rule(current_leaf, builtin::kEventSwitchTask,
                              item.target_state, TransitionKind::External,
                              nullptr, nullptr, 0, item.switch_reason);

    if (item.preempt_policy != PreemptPolicy::ForceImmediate) {
      // 检查所有前置拦截器
      if (!active_stack_.empty()) {
        const StateContext leaf_ctx = makeContext(
            active_stack_.back(),
            std::make_shared<const Event>(item.event), buildPathWithRoot());
        // 拦截器返回的具体拒绝原因
        std::string reject_reason;
        // 拦截器放行结果标记
        const bool intercepted_ok =
            checkInterceptors(synth_rule, leaf_ctx, item.event, reject_reason);
        if (isStoppingOrStopped()) {
          deferStopReceipt(std::move(item.receipt));
          return;
        }
        if (!intercepted_ok) {
          notifyTransitionRejected(TransitionRecord(
              current_leaf, item.target_state, builtin::kEventSwitchTask,
              reject_reason, now, false));
          if (isStoppingOrStopped()) {
            deferStopReceipt(std::move(item.receipt));
            return;
          }
          if (item.receipt) {
            item.receipt->settle(ErrorCode::TransitionRejected);
          }
          return;
        }
      }

      // 在 RejectIfBusy 策略下，若当前正处于抢占或周期 Running 状态则取消前直接拒绝
      if (item.preempt_policy == PreemptPolicy::RejectIfBusy &&
          (pending_preempt_.active ||
           last_update_result_ == UpdateResult::Running)) {
        notifyTransitionRejected(TransitionRecord(
            current_leaf, item.target_state, builtin::kEventSwitchTask,
            "State machine busy", now, false));
        if (isStoppingOrStopped()) {
          deferStopReceipt(std::move(item.receipt));
          return;
        }
        if (item.receipt) {
          item.receipt->settle(ErrorCode::PreemptRejected);
        }
        return;
      }

      // 计算目标路径与最小公共祖先索引
      const std::vector<StateId> target_path =
          resolveEntryPath(item.target_state);
      // 最小公共祖先退出边界索引
      const std::size_t lca_idx =
          computeExternalLcaIndex(active_stack_, target_path, item.target_state,
                                  false, 0);

      // 逐帧校验待退出状态是否允许被抢占（在触发任何 CancelToken 前校验）
      for (std::size_t i = active_stack_.size(); i > lca_idx; --i) {
        const ActiveFrame& frame = active_stack_[i - 1];
        const std::unordered_map<StateId, StateNode>::const_iterator node_it =
            nodes_.find(frame.state_id);
        if (node_it == nodes_.end()) {
          continue;
        }
        const StateContext ctx = makeContext(
            frame, std::make_shared<const Event>(item.event),
            buildPathWithRoot());
        // 当前活跃帧是否允许被抢占
        bool allow_preempt = true;
        try {
          allow_preempt = node_it->second.state->isPreemptable(ctx);
        } catch (const std::exception& ex) {
          logger_->error("Exception in isPreemptable of '" + frame.state_id +
                         "': " + ex.what());
          notifyError(ErrorCode::InternalError, ex.what());
          allow_preempt = false;
        } catch (...) {
          notifyError(ErrorCode::InternalError,
                      "Unknown exception in isPreemptable");
          allow_preempt = false;
        }
        if (isStoppingOrStopped()) {
          deferStopReceipt(std::move(item.receipt));
          return;
        }
        if (!allow_preempt) {
          notifyTransitionRejected(TransitionRecord(
              current_leaf, item.target_state, builtin::kEventSwitchTask,
              "State not preemptable: " + frame.state_id, now, false));
          if (isStoppingOrStopped()) {
            deferStopReceipt(std::move(item.receipt));
            return;
          }
          if (item.receipt) {
            item.receipt->settle(ErrorCode::PreemptRejected);
          }
          return;
        }
      }

      // 目标叶子状态标识
      const StateId target_leaf =
          target_path.empty() ? item.target_state : target_path.back();
      notifyPreemptStart(current_leaf, target_leaf, item.switch_reason);
      if (isStoppingOrStopped()) {
        deferStopReceipt(std::move(item.receipt));
        return;
      }
      startPreemptionOrExecute(
          target_path, item.target_state, item.switch_reason, item.event, false,
          TransitionRule(), lca_idx, false, std::move(item.receipt));
      return;
    }

    // ForceImmediate 强切策略：若存在挂起的协作抢占或队列中早于强切的普通切换则立即作废
    if (pending_preempt_.active) {
      if (pending_preempt_.switch_promise) {
        pending_preempt_.switch_promise->settle(ErrorCode::PreemptRejected);
      }
      pending_preempt_.clear();
      is_preempting_.store(false, std::memory_order_release);
      publishSnapshot();
    }
    queue_core_->drainStaleSwitchesBefore(item.seq);

    const std::vector<StateId> target_path =
        resolveEntryPath(item.target_state);
    // 强切场景下的最小公共祖先退出边界索引
    const std::size_t lca_idx = computeExternalLcaIndex(
        active_stack_, target_path, item.target_state, false, 0);
    // 目标叶子状态标识
    const StateId target_leaf =
        target_path.empty() ? item.target_state : target_path.back();
    notifyPreemptStart(current_leaf, target_leaf, item.switch_reason);
    if (isStoppingOrStopped()) {
      deferStopReceipt(std::move(item.receipt));
      return;
    }
    startPreemptionOrExecute(
        target_path, item.target_state, item.switch_reason, item.event, false,
        TransitionRule(), lca_idx, true, std::move(item.receipt));
  }

  // 调度普通事件（全局通配规则无条件优先 + 活跃链自底向上冒泡）
  void dispatchNormalEvent(const Event& event, std::uint64_t item_seq) {
    if (isStoppingOrStopped() || active_stack_.empty()) {
      return;
    }
    const std::shared_ptr<const Event> ev_ptr =
        std::make_shared<const Event>(event);
    const std::vector<StateId> path_with_root = buildPathWithRoot();
    // 触发事件时的当前叶子状态标识
    const StateId current_leaf = active_stack_.back().state_id;
    // 当前事件调度时间戳
    const TimePoint now = clock_->now();

    // 候选规则匹配结果变量
    bool found_candidate_rule = false;
    bool matched_passed = false;
    TransitionRule chosen_rule;
    // 命中规则是否来自全局通配列表
    bool from_global = false;
    // 命中规则对应的源状态栈帧下标
    std::size_t source_idx = active_stack_.size() - 1;
    // 规则被守卫或拦截器拒绝时的原因说明
    std::string reject_reason;

    // 统一评估指定规则列表中的候选转移规则（含守卫与拦截器检查）
    auto try_rules = [&](const std::vector<TransitionRule>& rules,
                         std::size_t frame_idx,
                         bool is_global) -> bool {
      const StateContext ctx =
          makeContext(active_stack_[frame_idx], ev_ptr, path_with_root);
      for (std::size_t r = 0; r < rules.size(); ++r) {
        if (isStoppingOrStopped()) {
          return false;
        }
        const TransitionRule& rule = rules[r];
        if (rule.event != event.id) {
          continue;
        }
        found_candidate_rule = true;
        // 转移守卫条件检查结果
        bool guard_ok = true;
        if (rule.guard) {
          try {
            guard_ok = rule.guard(ctx, event);
          } catch (const std::exception& ex) {
            logger_->error("Exception in guard for event '" + event.id +
                           "': " + ex.what());
            notifyError(ErrorCode::InternalError, ex.what());
            guard_ok = false;
          } catch (...) {
            notifyError(ErrorCode::InternalError, "Unknown exception in guard");
            guard_ok = false;
          }
          if (isStoppingOrStopped()) {
            return false;
          }
        }
        if (!guard_ok) {
          reject_reason = "Guard rejected";
          continue;
        }

        // 拦截器返回的具体拒绝原因
        std::string interceptor_reason;
        // 拦截器放行结果标记
        const bool interceptor_ok =
            checkInterceptors(rule, ctx, event, interceptor_reason);
        if (isStoppingOrStopped()) {
          return false;
        }
        if (!interceptor_ok) {
          reject_reason = interceptor_reason.empty() ? "Interceptor rejected"
                                                     : interceptor_reason;
          matched_passed = false;
          return true;
        }

        chosen_rule = rule;
        from_global = is_global;
        source_idx = frame_idx;
        matched_passed = true;
        return true;
      }
      return false;
    };

    // 无论事件优先级如何，始终优先检查全局通配规则，确保安全或全局抢占事件不被子状态吞没
    {
      // 是否已在全局通配规则中匹配到事件
      const bool handled =
          try_rules(global_rules_, active_stack_.size() - 1, true);
      if (isStoppingOrStopped()) {
        return;
      }
      if (handled && !matched_passed) {
        notifyTransitionRejected(TransitionRecord(
            current_leaf, "", event.id, reject_reason, now, false));
        return;
      }
    }

    // 若全局通配规则未命中或守卫未放行，自叶子状态沿活跃链向上冒泡匹配局部挂载规则
    if (!matched_passed) {
      for (std::size_t i = active_stack_.size(); i > 0; --i) {
        if (isStoppingOrStopped()) {
          return;
        }
        // 当前冒泡检查的活跃帧索引
        const std::size_t idx = i - 1;
        const std::unordered_map<StateId, StateNode>::const_iterator node_it =
            nodes_.find(active_stack_[idx].state_id);
        if (node_it == nodes_.end()) {
          continue;
        }
        // 当前活跃帧局部规则匹配结果
        const bool handled =
            try_rules(node_it->second.outgoing_rules, idx, false);
        if (isStoppingOrStopped()) {
          return;
        }
        if (handled) {
          if (!matched_passed) {
            notifyTransitionRejected(TransitionRecord(
                current_leaf, "", event.id, reject_reason, now, false));
            return;
          }
          break;
        }
      }
    }

    if (isStoppingOrStopped()) {
      return;
    }

    if (!matched_passed) {
      if (found_candidate_rule) {
        notifyTransitionRejected(TransitionRecord(
            current_leaf, "", event.id, reject_reason, now, false));
      }
      return;
    }

    // 内部转移语义：不退出与重进任何状态，仅执行转移动作
    if (chosen_rule.kind == TransitionKind::Internal) {
      if (chosen_rule.action) {
        StateContext action_ctx =
            makeContext(active_stack_[source_idx], ev_ptr, path_with_root);
        invokeTransitionAction(chosen_rule.action, action_ctx, event);
        if (isStoppingOrStopped()) {
          return;
        }
      }
      notifyTransition(TransitionRecord(
          current_leaf, current_leaf, event.id, chosen_rule.description, now,
          true));
      return;
    }

    // 若正在异步抢占期间被 Critical 事件规则覆盖，则作废原抢占、清理早于紧急事件的普通切换并立刻强切
    const bool is_critical_override =
        (event.priority == EventPriority::Critical);
    if (pending_preempt_.active && is_critical_override) {
      if (pending_preempt_.switch_promise) {
        pending_preempt_.switch_promise->settle(ErrorCode::PreemptRejected);
      }
      pending_preempt_.clear();
      is_preempting_.store(false, std::memory_order_release);
      publishSnapshot();
    }
    if (is_critical_override) {
      queue_core_->drainStaleSwitchesBefore(item_seq);
    }

    const std::vector<StateId> target_path = resolveEntryPath(chosen_rule.to);
    // 计算本次转移的最小公共祖先退出边界下标
    std::size_t lca_idx = 0;
    if (chosen_rule.kind == TransitionKind::Local) {
      lca_idx = computeLocalLcaIndex(active_stack_, target_path,
                                     from_global ? StateId() : chosen_rule.from,
                                     chosen_rule.to, !from_global, source_idx);
    } else {
      lca_idx = computeExternalLcaIndex(active_stack_, target_path,
                                        chosen_rule.to, !from_global,
                                        source_idx);
    }

    // 是否为状态自身产生的完成、失败或超时内置生命周期事件
    const bool is_builtin_lifecycle =
        (event.id == builtin::kEventStateSucceeded ||
         event.id == builtin::kEventStateFailed ||
         event.id == builtin::kEventStateTimeout);
    // 是否跳过异步清理微阶段直接强切
    const bool force_immediate = is_critical_override || is_builtin_lifecycle;

    startPreemptionOrExecute(
        target_path, chosen_rule.to, chosen_rule.description, event, true,
        chosen_rule, lca_idx, force_immediate, nullptr);
  }

  // 启动阶段一协作抢占或直接执行阶段二状态退出与进入
  void startPreemptionOrExecute(
      const std::vector<StateId>& target_path,
      const StateId& target_state,
      const std::string& reason,
      const Event& trigger_event,
      bool has_rule,
      const TransitionRule& rule,
      std::size_t lca_idx,
      bool force_immediate,
      std::shared_ptr<PromiseReceipt> receipt) {
    if (isStoppingOrStopped()) {
      deferStopReceipt(std::move(receipt));
      return;
    }

    // 收集需要异步清理的活跃帧索引及最大抢占宽限时长
    std::vector<std::size_t> cleanup_indices;
    Duration max_timeout = Duration::zero();
    const std::shared_ptr<const Event> ev_ptr =
        std::make_shared<const Event>(trigger_event);
    const std::vector<StateId> path_with_root = buildPathWithRoot();

    for (std::size_t i = active_stack_.size(); i > lca_idx; --i) {
      if (isStoppingOrStopped()) {
        deferStopReceipt(std::move(receipt));
        return;
      }
      // 待取消并检查抢占的栈帧索引
      const std::size_t idx = i - 1;
      ActiveFrame& frame = active_stack_[idx];
      frame.cancel_source.cancel();
      if (isStoppingOrStopped()) {
        deferStopReceipt(std::move(receipt));
        return;
      }

      if (force_immediate) {
        continue;
      }

      const std::unordered_map<StateId, StateNode>::const_iterator node_it =
          nodes_.find(frame.state_id);
      if (node_it == nodes_.end()) {
        continue;
      }
      StateContext ctx = makeContext(frame, ev_ptr, path_with_root);
      PreemptAck ack = PreemptAck::Immediate;
      try {
        ack = node_it->second.state->onPreemptRequested(ctx, reason);
      } catch (const std::exception& ex) {
        logger_->error("Exception in onPreemptRequested of '" + frame.state_id +
                       "': " + ex.what());
        notifyError(ErrorCode::InternalError, ex.what());
        ack = PreemptAck::Immediate;
      } catch (...) {
        notifyError(ErrorCode::InternalError,
                    "Unknown exception in onPreemptRequested");
        ack = PreemptAck::Immediate;
      }
      if (isStoppingOrStopped()) {
        deferStopReceipt(std::move(receipt));
        return;
      }

      if (ack == PreemptAck::AsyncCleanup) {
        cleanup_indices.push_back(idx);
        if (node_it->second.config.preempt_timeout > max_timeout) {
          max_timeout = node_it->second.config.preempt_timeout;
        }
      }
    }

    if (isStoppingOrStopped()) {
      deferStopReceipt(std::move(receipt));
      return;
    }

    if (cleanup_indices.empty()) {
      executePhase2Transition(target_path, reason, trigger_event, has_rule,
                              rule, lca_idx, std::move(receipt));
      return;
    }

    // 进入非阻塞 PendingPreempt 异步清理微阶段
    pending_preempt_.active = true;
    pending_preempt_.target_state = target_state;
    pending_preempt_.reason = reason;
    pending_preempt_.trigger_event = trigger_event;
    pending_preempt_.has_rule = has_rule;
    pending_preempt_.rule = rule;
    pending_preempt_.lca_idx = lca_idx;
    pending_preempt_.cleanup_indices = std::move(cleanup_indices);
    pending_preempt_.start_time = clock_->now();
    pending_preempt_.max_timeout = max_timeout;
    pending_preempt_.switch_promise = std::move(receipt);

    is_preempting_.store(true, std::memory_order_release);
    publishSnapshot();
  }

  // 在 tick() 中推进异步抢占清理进度并检查清理超时
  void advancePendingPreempt(Duration dt) {
    if (!pending_preempt_.active || isStoppingOrStopped()) {
      return;
    }

    const std::shared_ptr<const Event> ev_ptr =
        std::make_shared<const Event>(pending_preempt_.trigger_event);
    const std::vector<StateId> path_with_root = buildPathWithRoot();
    std::vector<std::size_t> remaining;

    for (std::size_t k = 0; k < pending_preempt_.cleanup_indices.size(); ++k) {
      if (isStoppingOrStopped() || !pending_preempt_.active) {
        return;
      }
      // 正在执行异步清理的活跃栈帧索引
      const std::size_t idx = pending_preempt_.cleanup_indices[k];
      if (idx >= active_stack_.size()) {
        continue;
      }
      ActiveFrame& frame = active_stack_[idx];
      const std::unordered_map<StateId, StateNode>::const_iterator node_it =
          nodes_.find(frame.state_id);
      if (node_it == nodes_.end()) {
        continue;
      }
      StateContext ctx = makeContext(frame, ev_ptr, path_with_root);
      PreemptCleanupStatus status = PreemptCleanupStatus::CleanedUp;
      try {
        status = node_it->second.state->onPreemptUpdate(ctx, dt);
      } catch (const std::exception& ex) {
        logger_->error("Exception in onPreemptUpdate of '" + frame.state_id +
                       "': " + ex.what());
        notifyError(ErrorCode::InternalError, ex.what());
        status = PreemptCleanupStatus::Failed;
      } catch (...) {
        notifyError(ErrorCode::InternalError,
                    "Unknown exception in onPreemptUpdate");
        status = PreemptCleanupStatus::Failed;
      }
      if (isStoppingOrStopped() || !pending_preempt_.active) {
        return;
      }

      if (status == PreemptCleanupStatus::InProgress) {
        remaining.push_back(idx);
      } else if (status == PreemptCleanupStatus::Failed) {
        logger_->warn("Preempt cleanup failed in state: " + frame.state_id);
        notifyError(ErrorCode::InternalError,
                    "Preempt cleanup failed in state: " + frame.state_id);
        if (isStoppingOrStopped() || !pending_preempt_.active) {
          return;
        }
      }
    }

    pending_preempt_.cleanup_indices = std::move(remaining);

    // 是否已满足结束异步抢占清理的条件
    bool should_finish = pending_preempt_.cleanup_indices.empty();
    if (!should_finish) {
      // 当前时钟时间点
      const TimePoint now = clock_->now();
      // 异步抢占清理已持续时长
      const Duration elapsed = (now >= pending_preempt_.start_time)
                                   ? (now - pending_preempt_.start_time)
                                   : Duration::zero();
      if (elapsed >= pending_preempt_.max_timeout) {
        // 超时时所处的当前叶子状态标识
        const StateId current_leaf =
            active_stack_.empty() ? StateId() : active_stack_.back().state_id;
        notifyTimeout(current_leaf, elapsed);
        if (isStoppingOrStopped() || !pending_preempt_.active) {
          return;
        }
        should_finish = true;
      }
    }

    if (!should_finish) {
      return;
    }

    // 保存待完成转换信息并退出 PendingPreempt 阶段
    const StateId target_state = pending_preempt_.target_state;
    const std::string reason = pending_preempt_.reason;
    const Event trigger_event = pending_preempt_.trigger_event;
    // 是否关联了显式转移规则
    const bool has_rule = pending_preempt_.has_rule;
    const TransitionRule rule = pending_preempt_.rule;
    // 最小公共祖先退出边界索引
    const std::size_t lca_idx = pending_preempt_.lca_idx;
    std::shared_ptr<PromiseReceipt> receipt =
        std::move(pending_preempt_.switch_promise);

    pending_preempt_.clear();
    is_preempting_.store(false, std::memory_order_release);

    const std::vector<StateId> target_path = resolveEntryPath(target_state);
    executePhase2Transition(target_path, reason, trigger_event, has_rule, rule,
                            lca_idx, std::move(receipt));
  }

  // 执行阶段二完整 LCA 转移（记录历史 -> 自底向上退出 -> 转移动作 -> 自顶向下进入 -> 结算回执）
  void executePhase2Transition(const std::vector<StateId>& target_path,
                               const std::string& reason,
                               const Event& trigger_event,
                               bool has_rule,
                               const TransitionRule& rule,
                               std::size_t lca_idx,
                               std::shared_ptr<PromiseReceipt> receipt) {
    if (isStoppingOrStopped()) {
      deferStopReceipt(std::move(receipt));
      return;
    }

    // 转移起始叶子状态标识
    const StateId from_leaf =
        active_stack_.empty() ? StateId() : active_stack_.back().state_id;
    // 转移目标叶子状态标识
    const StateId to_leaf = target_path.empty() ? StateId() : target_path.back();
    // 阶段二转移执行时间戳
    const TimePoint now = clock_->now();
    const std::shared_ptr<const Event> ev_ptr =
        std::make_shared<const Event>(trigger_event);

    // 在退出前将受影响复合状态的子路径写入浅/深历史缓存
    recordHistories(lca_idx);

    // 1. 自底向上退出直到 lca_idx
    exitStackDownTo(lca_idx, ev_ptr, now);
    if (isStoppingOrStopped()) {
      deferStopReceipt(std::move(receipt));
      return;
    }

    // 2. 执行转移动作并通知观测钩子
    if (has_rule && rule.action) {
      StateContext action_ctx = makeActionContext(ev_ptr, now);
      invokeTransitionAction(rule.action, action_ctx, trigger_event);
      if (isStoppingOrStopped()) {
        deferStopReceipt(std::move(receipt));
        return;
      }
    }

    // 记录给观测器的转移原因说明
    const std::string transition_reason =
        has_rule && !rule.description.empty() ? rule.description : reason;
    notifyTransition(TransitionRecord(from_leaf, to_leaf, trigger_event.id,
                                      transition_reason, now, true));
    if (isStoppingOrStopped()) {
      deferStopReceipt(std::move(receipt));
      return;
    }

    // 3. 自顶向下进入目标路径中的 [lca_idx .. size-1]
    last_update_result_ = UpdateResult::Idle;
    enterPathFrom(target_path, lca_idx, ev_ptr, now);
    if (isStoppingOrStopped()) {
      deferStopReceipt(std::move(receipt));
      return;
    }
    publishSnapshot();

    if (receipt) {
      receipt->settle(ErrorCode::Ok);
    }
  }

  // 记录即将退出的复合状态浅历史与深历史
  void recordHistories(std::size_t lca_idx) {
    if (active_stack_.size() < 2) {
      return;
    }
    for (std::size_t idx = lca_idx; idx + 1 < active_stack_.size(); ++idx) {
      const std::unordered_map<StateId, StateNode>::iterator node_it =
          nodes_.find(active_stack_[idx].state_id);
      if (node_it == nodes_.end() || !node_it->second.is_composite) {
        continue;
      }
      node_it->second.shallow_history = active_stack_[idx + 1].state_id;
      node_it->second.deep_history.clear();
      for (std::size_t j = idx + 1; j < active_stack_.size(); ++j) {
        node_it->second.deep_history.push_back(active_stack_[j].state_id);
      }
    }
  }

  // 自底向上退出活跃状态帧直到保留长度 keep_depth
  void exitStackDownTo(std::size_t keep_depth,
                       const std::shared_ptr<const Event>& trigger_event,
                       TimePoint now) {
    while (active_stack_.size() > keep_depth) {
      ActiveFrame& frame = active_stack_.back();
      queue_core_->removeActiveEpoch(frame.epoch);
      frame.cancel_source.cancel();

      const std::unordered_map<StateId, StateNode>::const_iterator node_it =
          nodes_.find(frame.state_id);
      if (node_it != nodes_.end()) {
        StateContext ctx =
            makeContext(frame, trigger_event, buildPathWithRoot());
        try {
          node_it->second.state->onExit(ctx);
        } catch (const std::exception& ex) {
          logger_->error("Exception in onExit of '" + frame.state_id +
                         "': " + ex.what());
          notifyError(ErrorCode::InternalError, ex.what());
        } catch (...) {
          notifyError(ErrorCode::InternalError, "Unknown exception in onExit");
        }
      }
      notifyStateExit(frame.state_id, now);
      active_stack_.pop_back();
    }
  }

  // 自顶向下沿目标路径从 start_idx 依次压栈并调用 onEnter
  void enterPathFrom(const std::vector<StateId>& target_path,
                     std::size_t start_idx,
                     const std::shared_ptr<const Event>& trigger_event,
                     TimePoint now) {
    for (std::size_t i = start_idx; i < target_path.size(); ++i) {
      if (isStoppingOrStopped()) {
        break;
      }
      const StateId& state_id = target_path[i];
      const std::unordered_map<StateId, StateNode>::const_iterator node_it =
          nodes_.find(state_id);
      if (node_it == nodes_.end()) {
        continue;
      }
      const StateNode& node = node_it->second;
      // 为新进入状态帧分配全局单调递增执行世代号
      const ExecutionEpoch epoch =
          next_epoch_.fetch_add(1, std::memory_order_relaxed);
      const std::shared_ptr<Blackboard> parent_bb =
          active_stack_.empty() ? root_blackboard_
                                : active_stack_.back().local_bb;
      const std::shared_ptr<Blackboard> local_bb =
          node.config.isolate_local_blackboard ? parent_bb->createChildScope()
                                               : parent_bb;

      active_stack_.emplace_back(state_id, epoch, local_bb, now);
      queue_core_->addActiveEpoch(epoch);

      StateContext ctx = makeContext(active_stack_.back(), trigger_event,
                                     buildPathWithRoot());
      try {
        node.state->onEnter(ctx);
      } catch (const std::exception& ex) {
        logger_->error("Exception in onEnter of '" + state_id +
                       "': " + ex.what());
        notifyError(ErrorCode::InternalError, ex.what());
      } catch (...) {
        notifyError(ErrorCode::InternalError, "Unknown exception in onEnter");
      }
      notifyStateEnter(state_id, now);
      if (isStoppingOrStopped()) {
        break;
      }
    }
  }

  // 解析从顶层到目标叶子状态的完整进入路径（含复合状态历史与默认初始子状态展开）
  std::vector<StateId> resolveEntryPath(const StateId& target_id) const {
    if (nodes_.find(target_id) == nodes_.end()) {
      return std::vector<StateId>();
    }

    // 1. 自 target_id 向上回溯至 root 构建祖先前缀
    std::vector<StateId> path;
    StateId curr = target_id;
    std::unordered_set<StateId> guard_set;
    while (!curr.empty() && curr != builtin::kRootStateId) {
      if (!guard_set.insert(curr).second) {
        break;
      }
      path.push_back(curr);
      const std::unordered_map<StateId, StateNode>::const_iterator it =
          nodes_.find(curr);
      if (it == nodes_.end()) {
        break;
      }
      curr = it->second.parent;
    }
    std::reverse(path.begin(), path.end());

    // 2. 若路径末尾为复合状态，按历史策略或初始子状态继续向下展开至叶子
    while (!path.empty()) {
      const StateId& tail = path.back();
      const std::unordered_map<StateId, StateNode>::const_iterator it =
          nodes_.find(tail);
      if (it == nodes_.end() || !it->second.is_composite) {
        break;
      }
      const StateNode& comp = it->second;
      if (comp.history_mode == HistoryMode::Deep ||
          comp.history_mode == HistoryMode::Shallow) {
        // 若该复合状态当前仍处于活跃栈中，优先使用尚未写入历史缓存的实时活跃子路径
        std::size_t active_idx = active_stack_.size();
        for (std::size_t i = 0; i < active_stack_.size(); ++i) {
          if (active_stack_[i].state_id == tail) {
            active_idx = i;
            break;
          }
        }
        if (active_idx < active_stack_.size() &&
            active_idx + 1 < active_stack_.size()) {
          if (comp.history_mode == HistoryMode::Deep) {
            // 校验活跃子路径后缀节点存在且未成环
            bool valid_live = true;
            // 用于防止实时深历史后缀出现重复状态引用的临时集合
            std::unordered_set<StateId> suffix_seen;
            for (std::size_t k = active_idx + 1; k < active_stack_.size();
                 ++k) {
              const StateId& child_id = active_stack_[k].state_id;
              if (nodes_.find(child_id) == nodes_.end() ||
                  guard_set.find(child_id) != guard_set.end() ||
                  !suffix_seen.insert(child_id).second) {
                valid_live = false;
                break;
              }
            }
            if (valid_live) {
              for (std::size_t k = active_idx + 1; k < active_stack_.size();
                   ++k) {
                const StateId& child_id = active_stack_[k].state_id;
                guard_set.insert(child_id);
                path.push_back(child_id);
              }
              continue;
            }
          } else {
            // 实时活跃栈中当前复合状态的直接子状态标识
            const StateId& live_child = active_stack_[active_idx + 1].state_id;
            if (nodes_.find(live_child) != nodes_.end() &&
                guard_set.insert(live_child).second) {
              path.push_back(live_child);
              continue;
            }
          }
        }
      }

      if (comp.history_mode == HistoryMode::Deep &&
          !comp.deep_history.empty()) {
        // 缓存深历史路径是否仍全部有效且无环
        bool valid_deep = true;
        for (std::size_t k = 0; k < comp.deep_history.size(); ++k) {
          if (nodes_.find(comp.deep_history[k]) == nodes_.end() ||
              !guard_set.insert(comp.deep_history[k]).second) {
            valid_deep = false;
            break;
          }
        }
        if (valid_deep) {
          path.insert(path.end(), comp.deep_history.begin(),
                      comp.deep_history.end());
          continue;
        }
      } else if (comp.history_mode == HistoryMode::Shallow &&
                 !comp.shallow_history.empty() &&
                 nodes_.find(comp.shallow_history) != nodes_.end() &&
                 guard_set.insert(comp.shallow_history).second) {
        path.push_back(comp.shallow_history);
        continue;
      }

      if (!comp.initial_child.empty() &&
          nodes_.find(comp.initial_child) != nodes_.end() &&
          guard_set.insert(comp.initial_child).second) {
        path.push_back(comp.initial_child);
      } else {
        break;
      }
    }
    return path;
  }

  // 计算新旧状态路径的最长公共前缀长度
  static std::size_t computeLcp(const std::vector<ActiveFrame>& old_stack,
                                const std::vector<StateId>& new_path) {
    // 两条状态路径的最小公共比较长度
    const std::size_t limit = std::min(old_stack.size(), new_path.size());
    // 当前逐级匹配的公共前缀索引
    std::size_t idx = 0;
    while (idx < limit && old_stack[idx].state_id == new_path[idx]) {
      ++idx;
    }
    return idx;
  }

  // 计算 External 语义下的最小公共祖先退出边界索引
  static std::size_t computeExternalLcaIndex(
      const std::vector<ActiveFrame>& old_stack,
      const std::vector<StateId>& new_path,
      const StateId& target_state,
      bool has_source_idx,
      std::size_t source_idx) {
    // 最小公共祖先退出边界下标
    std::size_t lca_idx = computeLcp(old_stack, new_path);
    if (has_source_idx && source_idx < lca_idx) {
      lca_idx = source_idx;
    }
    for (std::size_t i = 0; i < old_stack.size(); ++i) {
      if (old_stack[i].state_id == target_state) {
        if (i < lca_idx) {
          lca_idx = i;
        }
        break;
      }
    }
    if (lca_idx == old_stack.size() && lca_idx == new_path.size() &&
        lca_idx > 0) {
      --lca_idx;
    }
    return lca_idx;
  }

  // 计算 Local 语义下的最小公共祖先退出边界索引
  static std::size_t computeLocalLcaIndex(
      const std::vector<ActiveFrame>& old_stack,
      const std::vector<StateId>& new_path,
      const StateId& source_state,
      const StateId& target_state,
      bool has_source_idx,
      std::size_t source_idx) {
    // 新旧路径的最长公共前缀长度
    const std::size_t lcp = computeLcp(old_stack, new_path);
    // 仅当目标状态为源状态自身或其后代时，才启用源复合状态子树保留分支
    bool target_in_source_subtree = false;
    if (has_source_idx && !source_state.empty() &&
        source_idx < new_path.size() &&
        new_path[source_idx] == source_state) {
      for (std::size_t i = source_idx; i < new_path.size(); ++i) {
        if (new_path[i] == target_state) {
          target_in_source_subtree = true;
          break;
        }
      }
    }
    if (target_in_source_subtree) {
      // 目标位于源复合状态内部时保留源状态本身不退出
      std::size_t lca_idx = std::max(lcp, source_idx + 1);
      if (lca_idx == old_stack.size() && lca_idx == new_path.size() &&
          lca_idx > source_idx + 1) {
        // 若当前已处于目标子状态中，则仅退出并重进子状态本身而不退出源复合状态
        --lca_idx;
      }
      return lca_idx;
    }
    for (std::size_t i = 0; i < old_stack.size(); ++i) {
      if (old_stack[i].state_id == target_state) {
        return std::min(lcp, i + 1);
      }
    }
    if (has_source_idx && source_idx < lcp) {
      return source_idx;
    }
    return lcp;
  }

  // 生成包含隐式根节点的完整活跃状态路径列表
  std::vector<StateId> buildPathWithRoot() const {
    if (active_stack_.empty()) {
      return std::vector<StateId>();
    }
    std::vector<StateId> path;
    path.reserve(active_stack_.size() + 1);
    path.push_back(builtin::kRootStateId);
    for (std::size_t i = 0; i < active_stack_.size(); ++i) {
      path.push_back(active_stack_[i].state_id);
    }
    return path;
  }

  // 为指定活跃帧构造统一执行上下文
  StateContext makeContext(const ActiveFrame& frame,
                           const std::shared_ptr<const Event>& trigger_event,
                           const std::vector<StateId>& path_with_root) const {
    StateContextInit init;
    init.sink = queue_core_;
    init.root_blackboard = root_blackboard_;
    init.local_blackboard = frame.local_bb;
    init.cancel_token = frame.cancel_source.token();
    init.epoch = frame.epoch;
    init.state_id = frame.state_id;
    init.active_state_path = path_with_root;
    init.trigger_event = trigger_event;
    init.enter_time = frame.enter_time;
    init.clock = clock_;
    init.logger = logger_;
    return StateContext(std::move(init));
  }

  // 为转移动作构造上下文（处于源状态退出后、目标状态进入前的过渡栈帧视角）
  StateContext makeActionContext(
      const std::shared_ptr<const Event>& trigger_event,
      TimePoint now) const {
    if (!active_stack_.empty()) {
      return makeContext(active_stack_.back(), trigger_event,
                         buildPathWithRoot());
    }
    StateContextInit init;
    init.sink = queue_core_;
    init.root_blackboard = root_blackboard_;
    init.local_blackboard = root_blackboard_;
    init.epoch = 0;
    init.state_id = builtin::kRootStateId;
    init.active_state_path.push_back(builtin::kRootStateId);
    init.trigger_event = trigger_event;
    init.enter_time = now;
    init.clock = clock_;
    init.logger = logger_;
    return StateContext(std::move(init));
  }

  // 更新只读查询快照（供其他线程无阻塞查询当前状态与路径）
  void publishSnapshot() {
    std::lock_guard<std::mutex> lock(query_mutex_);
    published_running_ = running_.load(std::memory_order_acquire);
    published_preempting_ = is_preempting_.load(std::memory_order_acquire);
    published_active_path_.clear();
    published_active_path_.reserve(active_stack_.size());
    for (std::size_t i = 0; i < active_stack_.size(); ++i) {
      published_active_path_.push_back(active_stack_[i].state_id);
    }
    if (active_stack_.empty()) {
      has_leaf_enter_time_ = false;
      leaf_enter_time_ = TimePoint();
    } else {
      has_leaf_enter_time_ = true;
      leaf_enter_time_ = active_stack_.back().enter_time;
    }
  }

  // 拷贝当前已注册拦截器链并依次裁决转移是否放行
  bool checkInterceptors(const TransitionRule& rule,
                         const StateContext& ctx,
                         const Event& event,
                         std::string& out_reason) {
    std::vector<std::shared_ptr<ITransitionInterceptor>> interceptors_copy;
    {
      std::lock_guard<std::mutex> lock(hooks_mutex_);
      interceptors_copy = interceptors_;
    }
    for (std::size_t i = 0; i < interceptors_copy.size(); ++i) {
      if (isStoppingOrStopped()) {
        out_reason = "State machine stopped";
        return false;
      }
      if (!interceptors_copy[i]) {
        continue;
      }
      InterceptDecision decision;
      try {
        decision = interceptors_copy[i]->beforeTransition(rule, ctx, event);
      } catch (const std::exception& ex) {
        logger_->error(std::string("Exception in interceptor: ") + ex.what());
        notifyError(ErrorCode::InternalError, ex.what());
        out_reason = ex.what();
        return false;
      } catch (...) {
        notifyError(ErrorCode::InternalError,
                    "Unknown exception in interceptor");
        out_reason = "Unknown exception in interceptor";
        return false;
      }
      if (isStoppingOrStopped()) {
        out_reason = "State machine stopped";
        return false;
      }
      if (!decision.allow) {
        out_reason = decision.reject_reason;
        return false;
      }
    }
    return true;
  }

  // 安全执行转移动作回调
  void invokeTransitionAction(const TransitionActionFn& action,
                              StateContext& ctx,
                              const Event& event) {
    try {
      action(ctx, event);
    } catch (const std::exception& ex) {
      logger_->error(std::string("Exception in transition action: ") +
                     ex.what());
      notifyError(ErrorCode::InternalError, ex.what());
    } catch (...) {
      notifyError(ErrorCode::InternalError,
                  "Unknown exception in transition action");
    }
  }

  // 拷贝观测者列表并在无锁状态下多播通知
  std::vector<std::shared_ptr<IStateMachineObserver>> copyObservers() const {
    std::lock_guard<std::mutex> lock(hooks_mutex_);
    return observers_;
  }

  // 通知所有观测者状态进入事件
  void notifyStateEnter(const StateId& state_id, TimePoint ts) {
    const std::vector<std::shared_ptr<IStateMachineObserver>> obs =
        copyObservers();
    for (std::size_t i = 0; i < obs.size(); ++i) {
      if (!obs[i]) {
        continue;
      }
      try {
        obs[i]->onStateEnter(state_id, ts);
      } catch (...) {
      }
    }
  }

  // 通知所有观测者状态退出事件
  void notifyStateExit(const StateId& state_id, TimePoint ts) {
    const std::vector<std::shared_ptr<IStateMachineObserver>> obs =
        copyObservers();
    for (std::size_t i = 0; i < obs.size(); ++i) {
      if (!obs[i]) {
        continue;
      }
      try {
        obs[i]->onStateExit(state_id, ts);
      } catch (...) {
      }
    }
  }

  // 通知所有观测者状态转移完成事件
  void notifyTransition(const TransitionRecord& record) {
    const std::vector<std::shared_ptr<IStateMachineObserver>> obs =
        copyObservers();
    for (std::size_t i = 0; i < obs.size(); ++i) {
      if (!obs[i]) {
        continue;
      }
      try {
        obs[i]->onTransition(record);
      } catch (...) {
      }
    }
  }

  // 通知所有观测者状态转移被拒绝事件
  void notifyTransitionRejected(const TransitionRecord& record) {
    const std::vector<std::shared_ptr<IStateMachineObserver>> obs =
        copyObservers();
    for (std::size_t i = 0; i < obs.size(); ++i) {
      if (!obs[i]) {
        continue;
      }
      try {
        obs[i]->onTransitionRejected(record);
      } catch (...) {
      }
    }
  }

  // 通知所有观测者协作式抢占开始事件
  void notifyPreemptStart(const StateId& from,
                          const StateId& target,
                          const std::string& reason) {
    const std::vector<std::shared_ptr<IStateMachineObserver>> obs =
        copyObservers();
    for (std::size_t i = 0; i < obs.size(); ++i) {
      if (!obs[i]) {
        continue;
      }
      try {
        obs[i]->onPreemptStart(from, target, reason);
      } catch (...) {
      }
    }
  }

  // 通知所有观测者状态驻留或抢占清理超时事件
  void notifyTimeout(const StateId& state_id, Duration elapsed) {
    const std::vector<std::shared_ptr<IStateMachineObserver>> obs =
        copyObservers();
    for (std::size_t i = 0; i < obs.size(); ++i) {
      if (!obs[i]) {
        continue;
      }
      try {
        obs[i]->onTimeout(state_id, elapsed);
      } catch (...) {
      }
    }
  }

  // 通知所有观测者运行时错误事件
  void notifyError(ErrorCode code, const std::string& msg) {
    const std::vector<std::shared_ptr<IStateMachineObserver>> obs =
        copyObservers();
    for (std::size_t i = 0; i < obs.size(); ++i) {
      if (!obs[i]) {
        continue;
      }
      try {
        obs[i]->onError(code, msg);
      } catch (...) {
      }
    }
  }

  // 状态机运行配置选项
  StateMachineOptions options_;

  // 顶层初始状态唯一标识
  StateId initial_state_;

  // 全部注册转移规则原始顺序列表（用于图导出）
  std::vector<TransitionRule> all_transitions_;

  // 按注册顺序排列的非根状态标识列表
  std::vector<StateId> registration_order_;

  // 扁平状态节点哈希表
  std::unordered_map<StateId, StateNode> nodes_;

  // 按优先级降序排列的全局通配转移规则列表
  std::vector<TransitionRule> global_rules_;

  // 时钟接口指针
  std::shared_ptr<IClock> clock_;

  // 日志接口指针
  std::shared_ptr<ILogger> logger_;

  // 全局根黑板共享指针
  std::shared_ptr<Blackboard> root_blackboard_;

  // 有界优先级事件队列核心（兼任上下文事件接收端）
  std::shared_ptr<EventQueueCore> queue_core_;

  // 串行化状态机调度域的递归互斥锁
  std::recursive_mutex driver_mutex_;

  // 生命周期与调度步进嵌套深度（覆盖 start/stop/reset/tick/processEvents，防止回调重入破坏活跃栈）
  std::size_t step_depth_{0};

  // 步进执行期间收到的延迟停止请求标记
  bool deferred_stop_{false};

  // 步进执行期间收到的延迟重置请求标记
  bool deferred_reset_{false};

  // 步进执行期间因中止需延后在锁外结算的任务切换回执列表
  std::vector<std::shared_ptr<PromiseReceipt>> deferred_receipts_;

  // 运行时活跃状态帧栈（不含隐式根节点）
  std::vector<ActiveFrame> active_stack_;

  // 两阶段协作式抢占微阶段上下文
  PendingPreempt pending_preempt_;

  // 上一次周期更新的返回结果（用于 RejectIfBusy 判忙）
  UpdateResult last_update_result_{UpdateResult::Idle};

  // 是否已记录有效上一帧 tick 时间点（支持 MockClock 从零时刻启动）
  bool has_last_tick_{false};

  // 上一帧 tick 的时钟时间点
  TimePoint last_tick_time_{};

  // 全局单调递增执行世代号生成器（永不重置归零）
  std::atomic<ExecutionEpoch> next_epoch_{1};

  // 运行状态原子标志
  std::atomic<bool> running_{false};

  // 异步抢占清理中原子标志
  std::atomic<bool> is_preempting_{false};

  // 保护对外只读状态快照的叶子互斥锁
  mutable std::mutex query_mutex_;

  // 对外发布的运行状态快照
  bool published_running_{false};

  // 对外发布的抢占状态快照
  bool published_preempting_{false};

  // 对外发布的活跃状态路径快照（不含隐式根节点）
  std::vector<StateId> published_active_path_;

  // 是否存在有效活跃叶子进入时间快照
  bool has_leaf_enter_time_{false};

  // 活跃叶子状态进入时间点快照
  TimePoint leaf_enter_time_{};

  // 保护观测者与拦截器列表的叶子互斥锁
  mutable std::mutex hooks_mutex_;

  // 已注册的只读观测钩子列表
  std::vector<std::shared_ptr<IStateMachineObserver>> observers_;

  // 已注册的前置拦截器列表
  std::vector<std::shared_ptr<ITransitionInterceptor>> interceptors_;
};

// 由装配器通过已校验蓝图构造状态机实例
StateMachine::StateMachine(BuildSpec spec)
    : impl_(new Impl(std::move(spec))) {}

// 移动构造函数
StateMachine::StateMachine(StateMachine&&) noexcept = default;

// 移动赋值运算符
StateMachine& StateMachine::operator=(StateMachine&& other) noexcept {
  if (this != &other) {
    impl_.reset();
    impl_ = std::move(other.impl_);
  }
  return *this;
}

// 析构函数
StateMachine::~StateMachine() = default;

// 启动状态机并沿初始状态链进入默认叶子状态
ErrorCode StateMachine::start() {
  return impl_ ? impl_->start() : ErrorCode::NotStarted;
}

// 停止状态机并自底向上退出当前所有活跃状态
ErrorCode StateMachine::stop() {
  return impl_ ? impl_->stop() : ErrorCode::NotStarted;
}

// 停止并重置状态机运行态、事件队列、历史缓存与计时状态
ErrorCode StateMachine::reset() {
  return impl_ ? impl_->reset() : ErrorCode::NotStarted;
}

// 查询状态机当前是否处于运行状态
bool StateMachine::isRunning() const noexcept {
  return impl_ ? impl_->isRunning() : false;
}

// 查询状态机当前是否处于协作式抢占异步清理微阶段
bool StateMachine::isPreempting() const noexcept {
  return impl_ ? impl_->isPreempting() : false;
}

// 线程安全投递事件对象到有界优先级事件队列
ErrorCode StateMachine::postEvent(const Event& event) {
  return impl_ ? impl_->postEvent(event) : ErrorCode::NotStarted;
}

// 线程安全按事件标识与优先级构造并投递事件
ErrorCode StateMachine::postEvent(const EventId& event_id, EventPriority prio) {
  return postEvent(Event::make(event_id, prio, "external"));
}

// 仅当指定执行世代号仍处于活跃状态栈时投递事件
bool StateMachine::postEventIfCurrent(ExecutionEpoch epoch,
                                      const Event& event) {
  return impl_ ? impl_->postEventIfCurrent(epoch, event) : false;
}

// 仅当指定执行世代号仍处于活跃状态栈时按标识与优先级投递事件
bool StateMachine::postEventIfCurrent(ExecutionEpoch epoch,
                                      const EventId& event_id,
                                      EventPriority prio) {
  return postEventIfCurrent(epoch, Event::make(event_id, prio, "external"));
}

// 线程安全提交任务切换请求
ErrorCode StateMachine::switchTask(const StateId& target_state,
                                   PreemptPolicy policy,
                                   std::shared_ptr<Blackboard> task_params,
                                   const std::string& reason) {
  if (!impl_) {
    return ErrorCode::NotStarted;
  }
  return impl_->enqueueSwitchTask(target_state, policy, std::move(task_params),
                                  reason, nullptr);
}

// 线程安全提交异步任务切换请求并返回携带最终切换结果码的 future 回执
std::future<ErrorCode> StateMachine::switchTaskAsync(
    const StateId& target_state,
    PreemptPolicy policy,
    std::shared_ptr<Blackboard> task_params,
    const std::string& reason) {
  // 创建幂等回执包装体并获取 future
  std::shared_ptr<PromiseReceipt> receipt = std::make_shared<PromiseReceipt>();
  std::future<ErrorCode> fut = receipt->promise.get_future();
  if (!impl_) {
    receipt->settle(ErrorCode::NotStarted);
    return fut;
  }
  impl_->enqueueSwitchTask(target_state, policy, std::move(task_params), reason,
                           std::move(receipt));
  return fut;
}

// 混合驱动单步推进
ErrorCode StateMachine::tick() {
  return impl_ ? impl_->tick() : ErrorCode::NotStarted;
}

// 纯事件驱动推进
std::size_t StateMachine::processEvents(std::size_t max_events) {
  return impl_ ? impl_->processEvents(max_events) : 0;
}

// 注册或更新事件入队唤醒回调函数
void StateMachine::setWakeupCallback(WakeupCallback cb) {
  if (impl_) {
    impl_->setWakeupCallback(std::move(cb));
  }
}

// 注册只读状态机观测钩子
void StateMachine::addObserver(
    std::shared_ptr<IStateMachineObserver> observer) {
  if (impl_) {
    impl_->addObserver(std::move(observer));
  }
}

// 注销已注册的状态机观测钩子
void StateMachine::removeObserver(
    const std::shared_ptr<IStateMachineObserver>& observer) {
  if (impl_) {
    impl_->removeObserver(observer);
  }
}

// 注册状态转移前置拦截器
void StateMachine::addInterceptor(
    std::shared_ptr<ITransitionInterceptor> interceptor) {
  if (impl_) {
    impl_->addInterceptor(std::move(interceptor));
  }
}

// 注销已注册的状态转移前置拦截器
void StateMachine::removeInterceptor(
    const std::shared_ptr<ITransitionInterceptor>& interceptor) {
  if (impl_) {
    impl_->removeInterceptor(interceptor);
  }
}

// 获取状态机实例名称
const std::string& StateMachine::name() const noexcept {
  // 已移动对象兜底返回空字符串引用
  static const std::string empty_name;
  return impl_ ? impl_->name() : empty_name;
}

// 获取当前活跃叶子状态唯一标识
StateId StateMachine::currentState() const {
  return impl_ ? impl_->currentLeafState() : StateId();
}

// 获取当前活跃叶子状态唯一标识（兼容别名）
StateId StateMachine::currentLeafState() const {
  return impl_ ? impl_->currentLeafState() : StateId();
}

// 获取从根到当前叶子状态的完整活跃状态路径
std::vector<StateId> StateMachine::activeStatePath() const {
  return impl_ ? impl_->activeStatePath() : std::vector<StateId>();
}

// 计算当前活跃叶子状态已驻留的持续时间
Duration StateMachine::timeInState() const {
  return impl_ ? impl_->timeInState() : Duration::zero();
}

// 获取状态机全局根黑板共享指针
std::shared_ptr<Blackboard> StateMachine::blackboard() const {
  return impl_ ? impl_->blackboard() : std::shared_ptr<Blackboard>();
}

// 查询当前活跃状态链与全局规则可响应的事件标识列表
std::vector<EventId> StateMachine::availableEvents() const {
  return impl_ ? impl_->availableEvents() : std::vector<EventId>();
}

// 查询所有已注册状态唯一标识列表
std::vector<StateId> StateMachine::registeredStates() const {
  return impl_ ? impl_->registeredStates() : std::vector<StateId>();
}

// 导出状态机拓扑与当前活跃路径的可视化图文本
std::string StateMachine::exportGraph(const IGraphExporter& exporter) const {
  return impl_ ? impl_->exportGraph(exporter) : std::string();
}

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
