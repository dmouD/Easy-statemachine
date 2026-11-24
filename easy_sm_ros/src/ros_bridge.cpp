#include "easy_sm_ros/ros_bridge.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <future>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "easy_sm/core/hooks.hpp"
#include "easy_sm/core/visualizer.hpp"
#include "easy_sm_msgs/action/execute_task.hpp"
#include "easy_sm_msgs/srv/get_status.hpp"
#include "easy_sm_msgs/srv/list_states.hpp"
#include "easy_sm_msgs/srv/post_event.hpp"
#include "easy_sm_msgs/srv/switch_task.hpp"
#include "easy_sm_ros/ros_clock.hpp"
#include "easy_sm_ros/ros_logger.hpp"
#include "rclcpp/create_publisher.hpp"
#include "rclcpp/create_service.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/timer.hpp"
#include "rclcpp_action/create_server.hpp"
#include "rclcpp_action/server.hpp"
#include "rclcpp_action/server_goal_handle.hpp"

namespace easy_sm {
namespace ros {

namespace {

// 将核心错误码枚举转换为整数响应码
inline std::int32_t toMsgErrorCode(easy_sm::core::ErrorCode code) noexcept {
  return static_cast<std::int32_t>(code);
}

// 规范化 ROS 话题与服务命名前缀（空串保持为空，其余确保以 '/' 结尾）
std::string normalizePrefix(const std::string& raw_prefix) {
  if (raw_prefix.empty()) {
    return std::string();
  }
  if (raw_prefix == "~") {
    return std::string("~/");
  }
  if (raw_prefix.back() == '/') {
    return raw_prefix;
  }
  return raw_prefix + "/";
}

// 将核心时间点转换为 ROS builtin_interfaces::msg::Time 消息
builtin_interfaces::msg::Time toRosTimeMsg(
    easy_sm::core::TimePoint tp,
    const rclcpp::node_interfaces::NodeClockInterface::SharedPtr& node_clock) {
  // 目标 ROS 时间消息对象
  builtin_interfaces::msg::Time stamp;
  if (tp != easy_sm::core::TimePoint()) {
    // 距离时钟纪元的纳秒计数
    const std::int64_t ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            tp.time_since_epoch())
            .count();
    if (ns >= 0) {
      stamp.sec = static_cast<std::int32_t>(ns / 1000000000LL);
      stamp.nanosec = static_cast<std::uint32_t>(ns % 1000000000LL);
      return stamp;
    }
  }
  if (node_clock && node_clock->get_clock()) {
    // 回退读取节点当前时钟时间
    const std::int64_t clk_ns = node_clock->get_clock()->now().nanoseconds();
    // 钳位非负纳秒计数
    const std::int64_t safe_ns = (clk_ns > 0) ? clk_ns : 0;
    stamp.sec = static_cast<std::int32_t>(safe_ns / 1000000000LL);
    stamp.nanosec = static_cast<std::uint32_t>(safe_ns % 1000000000LL);
  }
  return stamp;
}

// 将秒级浮点频率安全转换为正纳秒定时器周期（最小 1ms）
std::chrono::nanoseconds rateHzToPeriodNs(double rate_hz) {
  // 浮点秒级周期
  const double sec = 1.0 / rate_hz;
  // 转换后的纳秒周期
  std::chrono::nanoseconds ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(sec));
  if (ns < std::chrono::milliseconds(1)) {
    ns = std::chrono::milliseconds(1);
  }
  return ns;
}

// 暂存待校验并写入黑板的参数条目结构体
struct ParsedKeyValue {
  // 解析后的数据类型分类枚举
  enum class Kind {
    // 字符串类型
    String,
    // 布尔类型
    Bool,
    // 32位有符号整数类型
    Int,
    // 64位有符号整数类型
    Int64,
    // 双精度浮点数类型
    Double
  };

  // 参数键名称
  std::string key;

  // 参数类型分类
  Kind kind{Kind::String};

  // 字符串值
  std::string str_val;

  // 布尔值
  bool bool_val{false};

  // 32位整数值
  int int_val{0};

  // 64位整数值
  std::int64_t int64_val{0};

  // 双精度浮点值
  double double_val{0.0};
};

// 无异常解析单条 KeyValue 消息
bool parseSingleKeyValue(const easy_sm_msgs::msg::KeyValue& kv,
                         ParsedKeyValue& out_parsed,
                         std::string* error_message) {
  if (kv.key.empty()) {
    if (error_message != nullptr) {
      *error_message = "KeyValue key must not be empty";
    }
    return false;
  }

  out_parsed.key = kv.key;
  if (kv.type_hint.empty() || kv.type_hint == "string") {
    out_parsed.kind = ParsedKeyValue::Kind::String;
    out_parsed.str_val = kv.value;
    return true;
  }

  if (kv.type_hint == "bool") {
    if (kv.value == "true" || kv.value == "1") {
      out_parsed.kind = ParsedKeyValue::Kind::Bool;
      out_parsed.bool_val = true;
      return true;
    }
    if (kv.value == "false" || kv.value == "0") {
      out_parsed.kind = ParsedKeyValue::Kind::Bool;
      out_parsed.bool_val = false;
      return true;
    }
    if (error_message != nullptr) {
      *error_message = "Invalid bool value for key '" + kv.key +
                       "': '" + kv.value + "'";
    }
    return false;
  }

  if (kv.type_hint == "int") {
    if (kv.value.empty()) {
      if (error_message != nullptr) {
        *error_message = "Empty int value for key '" + kv.key + "'";
      }
      return false;
    }
    errno = 0;
    // 字符串转换结束指针
    char* end_ptr = nullptr;
    // 解析得到的长整型数值
    const long parsed = std::strtol(kv.value.c_str(), &end_ptr, 10);
    if (errno == ERANGE || end_ptr == kv.value.c_str() ||
        end_ptr == nullptr || *end_ptr != '\0' ||
        parsed < static_cast<long>(INT_MIN) ||
        parsed > static_cast<long>(INT_MAX)) {
      if (error_message != nullptr) {
        *error_message = "Invalid int value for key '" + kv.key +
                         "': '" + kv.value + "'";
      }
      return false;
    }
    out_parsed.kind = ParsedKeyValue::Kind::Int;
    out_parsed.int_val = static_cast<int>(parsed);
    return true;
  }

  if (kv.type_hint == "int64") {
    if (kv.value.empty()) {
      if (error_message != nullptr) {
        *error_message = "Empty int64 value for key '" + kv.key + "'";
      }
      return false;
    }
    errno = 0;
    // 字符串转换结束指针
    char* end_ptr = nullptr;
    // 解析得到的64位长整型数值
    const long long parsed = std::strtoll(kv.value.c_str(), &end_ptr, 10);
    if (errno == ERANGE || end_ptr == kv.value.c_str() ||
        end_ptr == nullptr || *end_ptr != '\0') {
      if (error_message != nullptr) {
        *error_message = "Invalid int64 value for key '" + kv.key +
                         "': '" + kv.value + "'";
      }
      return false;
    }
    out_parsed.kind = ParsedKeyValue::Kind::Int64;
    out_parsed.int64_val = static_cast<std::int64_t>(parsed);
    return true;
  }

  if (kv.type_hint == "double") {
    if (kv.value.empty()) {
      if (error_message != nullptr) {
        *error_message = "Empty double value for key '" + kv.key + "'";
      }
      return false;
    }
    errno = 0;
    // 字符串转换结束指针
    char* end_ptr = nullptr;
    // 解析得到的双精度浮点数值
    const double parsed = std::strtod(kv.value.c_str(), &end_ptr);
    if (errno == ERANGE || end_ptr == kv.value.c_str() ||
        end_ptr == nullptr || *end_ptr != '\0' || !std::isfinite(parsed)) {
      if (error_message != nullptr) {
        *error_message = "Invalid double value for key '" + kv.key +
                         "': '" + kv.value + "'";
      }
      return false;
    }
    out_parsed.kind = ParsedKeyValue::Kind::Double;
    out_parsed.double_val = parsed;
    return true;
  }

  if (error_message != nullptr) {
    *error_message = "Unsupported KeyValue type_hint '" + kv.type_hint +
                     "' for key '" + kv.key + "'";
  }
  return false;
}

}  // 结束匿名命名空间

// 将 ROS KeyValue 列表解析并写入黑板（全量校验通过后再写入，防止半写污染）
bool applyKeyValuesToBlackboard(
    const std::vector<easy_sm_msgs::msg::KeyValue>& key_values,
    easy_sm::core::Blackboard& blackboard,
    std::string* error_message) {
  // 预解析通过的参数条目列表
  std::vector<ParsedKeyValue> parsed_items;
  parsed_items.reserve(key_values.size());

  for (const auto& kv : key_values) {
    // 单条解析临时结果
    ParsedKeyValue item;
    if (!parseSingleKeyValue(kv, item, error_message)) {
      return false;
    }
    parsed_items.push_back(std::move(item));
  }

  for (const auto& item : parsed_items) {
    switch (item.kind) {
      case ParsedKeyValue::Kind::String:
        blackboard.set<std::string>(item.key, item.str_val);
        break;
      case ParsedKeyValue::Kind::Bool:
        blackboard.set<bool>(item.key, item.bool_val);
        break;
      case ParsedKeyValue::Kind::Int:
        blackboard.set<int>(item.key, item.int_val);
        break;
      case ParsedKeyValue::Kind::Int64:
        blackboard.set<std::int64_t>(item.key, item.int64_val);
        break;
      case ParsedKeyValue::Kind::Double:
        blackboard.set<double>(item.key, item.double_val);
        break;
    }
  }
  return true;
}

// 将黑板调试摘要导出为按 key 字典序排列的 KeyValue 列表
std::vector<easy_sm_msgs::msg::KeyValue> blackboardToKeyValues(
    const easy_sm::core::Blackboard& blackboard) {
  // 黑板摘要键值对映射
  const std::unordered_map<std::string, std::string> summary =
      blackboard.dumpSummary(true);
  // 按字典序排序的键名列表
  std::vector<std::string> sorted_keys;
  sorted_keys.reserve(summary.size());
  for (const auto& entry : summary) {
    sorted_keys.push_back(entry.first);
  }
  std::sort(sorted_keys.begin(), sorted_keys.end());

  // 导出的 KeyValue 列表结果
  std::vector<easy_sm_msgs::msg::KeyValue> result;
  result.reserve(sorted_keys.size());
  for (const auto& key : sorted_keys) {
    // 单条 KeyValue 消息
    easy_sm_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = summary.at(key);
    kv.type_hint = "string";
    result.push_back(std::move(kv));
  }
  return result;
}

// 桥接器内部共享实现类定义
class RosStateMachineBridge::Impl
    : public std::enable_shared_from_this<RosStateMachineBridge::Impl> {
 public:
  // ExecuteTask 动作服务类型别名
  using ExecuteTaskAction = easy_sm_msgs::action::ExecuteTask;

  // ExecuteTask 服务端目标句柄类型别名
  using ExecuteGoalHandle =
      rclcpp_action::ServerGoalHandle<ExecuteTaskAction>;

  // SwitchTask 服务类型别名
  using SwitchTaskSrv = easy_sm_msgs::srv::SwitchTask;

  // 挂起的异步 SwitchTask 延迟响应上下文结构体
  struct PendingSwitchRequest {
    // 关联的服务端共享指针，用于回调外异步发送响应
    std::shared_ptr<rclcpp::Service<SwitchTaskSrv>> service;

    // 关联的 RMW 请求头指针
    std::shared_ptr<rmw_request_id_t> request_header;

    // 核心状态机异步切换任务的结果 Future
    std::future<easy_sm::core::ErrorCode> future;

    // 发起切换前所处的叶子状态标识
    std::string previous_state;

    // 本次切换请求的目标状态标识
    std::string target_state;
  };

  // 当前正在执行的 ExecuteTask 动作目标追踪上下文结构体
  struct ActiveExecuteGoal {
    // 当前活跃目标句柄
    std::shared_ptr<ExecuteGoalHandle> goal_handle;

    // 请求执行的目标状态标识
    std::string target_state;

    // 客户端指定的超时秒数（0 表示不限桥接侧超时）
    float timeout_sec{0.0f};

    // 目标开始执行的单调墙钟时间点
    std::chrono::steady_clock::time_point start_time;

    // 发起任务切换的共享 Future
    std::shared_future<easy_sm::core::ErrorCode> switch_future;

    // 标记 switchTaskAsync Future 是否已结算
    bool switch_settled{false};

    // 标记状态机是否已实际进入过目标状态
    bool target_entered{false};

    // 标记目标状态当前是否正处于活跃状态栈中
    bool in_target_state{false};

    // 标记在本次目标执行期间是否已退出过目标状态
    bool target_exited{false};

    // 标记是否已经收到终结事件并待回传结果
    bool has_terminal_outcome{false};

    // 目标是否执行成功
    bool succeeded{false};

    // 是否因任务被取消而结束
    bool canceled{false};

    // 终结时的最终状态标识
    std::string final_state;

    // 终结错误码
    easy_sm::core::ErrorCode error_code{easy_sm::core::ErrorCode::Ok};

    // 终结描述信息
    std::string message;
  };

  // 桥接状态机只读观测器实现类，将核心转移与错误事件转发至 ROS 2 话题和动作追踪器
  class RosObserver : public easy_sm::core::IStateMachineObserver {
   public:
    // 使用所属桥接实现弱引用构造观测器
    explicit RosObserver(std::weak_ptr<Impl> owner)
        : owner_(std::move(owner)) {}

    // 状态进入时更新 ExecuteTask 活跃状态标记
    void onStateEnter(const easy_sm::core::StateId& state_id,
                      easy_sm::core::TimePoint) override {
      // 尝试提升弱引用确保桥接实现存活
      const std::shared_ptr<Impl> impl = owner_.lock();
      if (!impl || !impl->alive_.load()) {
        return;
      }
      impl->handleObserverStateEnter(state_id);
    }

    // 状态退出时更新 ExecuteTask 退出标记
    void onStateExit(const easy_sm::core::StateId& state_id,
                     easy_sm::core::TimePoint) override {
      // 尝试提升弱引用确保桥接实现存活
      const std::shared_ptr<Impl> impl = owner_.lock();
      if (!impl || !impl->alive_.load()) {
        return;
      }
      impl->handleObserverStateExit(state_id);
    }

    // 状态转移成功执行后发布 ~/transitions、~/status 并更新 ExecuteTask 状态
    void onTransition(const easy_sm::core::TransitionRecord& record) override {
      // 尝试提升弱引用确保桥接实现存活
      const std::shared_ptr<Impl> impl = owner_.lock();
      if (!impl || !impl->alive_.load()) {
        return;
      }
      impl->publishTransitionRecord(record);
      impl->publishStatus();
      impl->handleObserverTransition(record);
    }

    // 状态转移被守卫或拦截器拒绝后发布带 accepted=false 的 ~/transitions 事件
    void onTransitionRejected(
        const easy_sm::core::TransitionRecord& record) override {
      // 尝试提升弱引用确保桥接实现存活
      const std::shared_ptr<Impl> impl = owner_.lock();
      if (!impl || !impl->alive_.load()) {
        return;
      }
      impl->publishTransitionRecord(record);
    }

    // 状态超时触发时记录并在需要时推进动作状态
    void onTimeout(const easy_sm::core::StateId& state_id,
                   easy_sm::core::Duration) override {
      // 尝试提升弱引用确保桥接实现存活
      const std::shared_ptr<Impl> impl = owner_.lock();
      if (!impl || !impl->alive_.load()) {
        return;
      }
      impl->handleObserverTimeout(state_id);
    }

    // 线程安全处理状态机错误回调（可能由多个外部线程并发触发）
    void onError(easy_sm::core::ErrorCode code,
                 const std::string& message) override {
      // 尝试提升弱引用确保桥接实现存活
      const std::shared_ptr<Impl> impl = owner_.lock();
      if (!impl || !impl->alive_.load() || !rclcpp::ok()) {
        return;
      }
      std::lock_guard<std::mutex> lock(impl->observer_mutex_);
      if (!impl->alive_.load()) {
        return;
      }
      RCLCPP_ERROR(impl->node_interfaces_.node_logging->get_logger(),
                   "StateMachine error [%d]: %s", static_cast<int>(code),
                   message.c_str());
    }

   private:
    // 指向所属桥接实现对象的弱引用
    std::weak_ptr<Impl> owner_;
  };

  // 使用节点接口集合、核心状态机与桥接配置构造共享实现对象
  Impl(RosNodeInterfaces node_interfaces,
       std::shared_ptr<easy_sm::core::StateMachine> state_machine,
       BridgeOptions options)
      : node_interfaces_(std::move(node_interfaces)),
        sm_(std::move(state_machine)),
        options_(std::move(options)),
        prefix_(normalizePrefix(options_.namespace_prefix)) {
    if (!node_interfaces_.isValid()) {
      throw std::invalid_argument(
          "RosNodeInterfaces must contain valid node interfaces");
    }
    if (!sm_) {
      throw std::invalid_argument("StateMachine pointer must not be null");
    }
    if (!std::isfinite(options_.tick_rate_hz) || options_.tick_rate_hz < 0.0) {
      throw std::invalid_argument(
          "BridgeOptions::tick_rate_hz must be finite and >= 0");
    }
    if (!std::isfinite(options_.status_publish_rate_hz) ||
        options_.status_publish_rate_hz < 0.0) {
      throw std::invalid_argument(
          "BridgeOptions::status_publish_rate_hz must be finite and >= 0");
    }
  }

  // 初始化回调组、观测器、话题、服务、动作服务端及墙钟定时器
  void initialize() {
    // 指向当前实现对象的弱引用，供所有异步 ROS 回调持有
    const std::weak_ptr<Impl> weak_self = weak_from_this();

    // 配置隔离回调组，避免阻塞执行器
    if (options_.use_separate_callback_groups) {
      tick_cb_group_ =
          options_.tick_callback_group
              ? options_.tick_callback_group
              : node_interfaces_.node_base->create_callback_group(
                    rclcpp::CallbackGroupType::MutuallyExclusive);
      service_cb_group_ =
          options_.service_callback_group
              ? options_.service_callback_group
              : node_interfaces_.node_base->create_callback_group(
                    rclcpp::CallbackGroupType::Reentrant);
      action_cb_group_ =
          options_.action_callback_group
              ? options_.action_callback_group
              : node_interfaces_.node_base->create_callback_group(
                    rclcpp::CallbackGroupType::Reentrant);
    } else {
      tick_cb_group_ = options_.tick_callback_group;
      service_cb_group_ = options_.service_callback_group;
      action_cb_group_ = options_.action_callback_group;
    }

    // 注册观测器到核心状态机
    observer_ = std::make_shared<RosObserver>(weak_self);
    sm_->addObserver(observer_);

    // 创建 ~/status 发布者（TransientLocal 保证迟到订阅者立即收到最新快照）
    rclcpp::QoS status_qos(1);
    status_qos.transient_local().reliable();
    status_pub_ =
        rclcpp::create_publisher<easy_sm_msgs::msg::StateMachineStatus>(
            node_interfaces_.node_parameters, node_interfaces_.node_topics,
            prefix_ + "status", status_qos);

    // 创建 ~/transitions 审计事件发布者
    rclcpp::QoS transitions_qos(rclcpp::KeepLast(64));
    transitions_qos.reliable();
    transitions_pub_ =
        rclcpp::create_publisher<easy_sm_msgs::msg::TransitionEvent>(
            node_interfaces_.node_parameters, node_interfaces_.node_topics,
            prefix_ + "transitions", transitions_qos);

    // 创建 ~/post_event 服务
    post_event_srv_ = rclcpp::create_service<easy_sm_msgs::srv::PostEvent>(
        node_interfaces_.node_base, node_interfaces_.node_services,
        prefix_ + "post_event",
        [weak_self](
            const std::shared_ptr<easy_sm_msgs::srv::PostEvent::Request> req,
            std::shared_ptr<easy_sm_msgs::srv::PostEvent::Response> resp) {
          // 提升弱引用处理事件投递请求
          const std::shared_ptr<Impl> self = weak_self.lock();
          if (!self || !self->alive_.load()) {
            resp->accepted = false;
            resp->error_code =
                toMsgErrorCode(easy_sm::core::ErrorCode::NotStarted);
            resp->message = "Bridge is shutting down";
            return;
          }
          self->handlePostEvent(req, resp);
        },
        rclcpp::ServicesQoS(), service_cb_group_);

    // 创建 ~/switch_task 延迟响应服务，防止在回调线程同步等待造成死锁
    switch_task_srv_ = rclcpp::create_service<SwitchTaskSrv>(
        node_interfaces_.node_base, node_interfaces_.node_services,
        prefix_ + "switch_task",
        [weak_self](
            std::shared_ptr<rclcpp::Service<SwitchTaskSrv>> service,
            std::shared_ptr<rmw_request_id_t> request_header,
            std::shared_ptr<SwitchTaskSrv::Request> req) {
          // 提升弱引用处理延迟任务切换请求
          const std::shared_ptr<Impl> self = weak_self.lock();
          if (!self || !self->alive_.load()) {
            // 构造拒绝响应消息
            SwitchTaskSrv::Response resp;
            resp.accepted = false;
            resp.error_code =
                toMsgErrorCode(easy_sm::core::ErrorCode::NotStarted);
            resp.message = "Bridge is shutting down";
            if (service && request_header && rclcpp::ok()) {
              service->send_response(*request_header, resp);
            }
            return;
          }
          self->handleSwitchTaskDeferred(std::move(service),
                                         std::move(request_header),
                                         std::move(req));
        },
        rclcpp::ServicesQoS(), service_cb_group_);

    // 创建 ~/get_status 查询服务
    get_status_srv_ = rclcpp::create_service<easy_sm_msgs::srv::GetStatus>(
        node_interfaces_.node_base, node_interfaces_.node_services,
        prefix_ + "get_status",
        [weak_self](
            const std::shared_ptr<easy_sm_msgs::srv::GetStatus::Request> req,
            std::shared_ptr<easy_sm_msgs::srv::GetStatus::Response> resp) {
          // 提升弱引用组装状态与黑板快照
          const std::shared_ptr<Impl> self = weak_self.lock();
          if (!self || !self->alive_.load()) {
            return;
          }
          self->handleGetStatus(req, resp);
        },
        rclcpp::ServicesQoS(), service_cb_group_);

    // 创建 ~/list_states 拓扑查询服务
    list_states_srv_ = rclcpp::create_service<easy_sm_msgs::srv::ListStates>(
        node_interfaces_.node_base, node_interfaces_.node_services,
        prefix_ + "list_states",
        [weak_self](
            const std::shared_ptr<easy_sm_msgs::srv::ListStates::Request> req,
            std::shared_ptr<easy_sm_msgs::srv::ListStates::Response> resp) {
          // 提升弱引用导出状态列表与拓扑图
          const std::shared_ptr<Impl> self = weak_self.lock();
          if (!self || !self->alive_.load()) {
            return;
          }
          self->handleListStates(req, resp);
        },
        rclcpp::ServicesQoS(), service_cb_group_);

    // 创建 ~/execute_task 非阻塞动作服务端
    execute_task_server_ = rclcpp_action::create_server<ExecuteTaskAction>(
        node_interfaces_.node_base, node_interfaces_.node_clock,
        node_interfaces_.node_logging, node_interfaces_.node_waitables,
        prefix_ + "execute_task",
        [weak_self](
            const rclcpp_action::GoalUUID&,
            std::shared_ptr<const ExecuteTaskAction::Goal> goal) {
          // 提升弱引用校验动作目标
          const std::shared_ptr<Impl> self = weak_self.lock();
          if (!self || !self->alive_.load()) {
            return rclcpp_action::GoalResponse::REJECT;
          }
          return self->handleExecuteGoal(std::move(goal));
        },
        [weak_self](std::shared_ptr<ExecuteGoalHandle> goal_handle) {
          // 提升弱引用受理动作取消请求
          const std::shared_ptr<Impl> self = weak_self.lock();
          if (!self || !self->alive_.load()) {
            return rclcpp_action::CancelResponse::REJECT;
          }
          (void)goal_handle;
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [weak_self](std::shared_ptr<ExecuteGoalHandle> goal_handle) {
          // 提升弱引用开始非阻塞追踪动作执行
          const std::shared_ptr<Impl> self = weak_self.lock();
          if (!self || !self->alive_.load()) {
            if (goal_handle) {
              // 桥接关闭时中止新受理目标
              auto res = std::make_shared<ExecuteTaskAction::Result>();
              res->success = false;
              res->error_code =
                  toMsgErrorCode(easy_sm::core::ErrorCode::NotStarted);
              res->message = "Bridge is shutting down";
              goal_handle->abort(res);
            }
            return;
          }
          self->handleExecuteAccepted(std::move(goal_handle));
        },
        rcl_action_server_get_default_options(), action_cb_group_);

    // 创建墙钟定时器驱动核心 tick（若配置为禁用自动 tick 则启动轻量轮询定时器）
    if (options_.tick_rate_hz > 0.0) {
      // 计算 tick 定时器周期
      const std::chrono::nanoseconds tick_period =
          rateHzToPeriodNs(options_.tick_rate_hz);
      tick_timer_ = rclcpp::create_wall_timer(
          tick_period,
          [weak_self]() {
            // 提升弱引用推进状态机并轮询异步请求
            const std::shared_ptr<Impl> self = weak_self.lock();
            if (!self || !self->alive_.load()) {
              return;
            }
            self->onTickTimer(true);
          },
          tick_cb_group_, node_interfaces_.node_base.get(),
          node_interfaces_.node_timers.get(), false);
    } else {
      // 纯事件驱动模式下使用 20ms 轻量墙钟定时器仅负责结算延迟服务和动作超时
      tick_timer_ = rclcpp::create_wall_timer(
          std::chrono::milliseconds(20),
          [weak_self]() {
            // 提升弱引用轮询延迟响应与动作超时
            const std::shared_ptr<Impl> self = weak_self.lock();
            if (!self || !self->alive_.load()) {
              return;
            }
            self->onTickTimer(false);
          },
          tick_cb_group_, node_interfaces_.node_base.get(),
          node_interfaces_.node_timers.get(), false);
    }

    // 创建周期状态快照发布墙钟定时器
    if (options_.status_publish_rate_hz > 0.0) {
      // 计算状态快照发布周期
      const std::chrono::nanoseconds status_period =
          rateHzToPeriodNs(options_.status_publish_rate_hz);
      status_timer_ = rclcpp::create_wall_timer(
          status_period,
          [weak_self]() {
            // 提升弱引用发布状态快照
            const std::shared_ptr<Impl> self = weak_self.lock();
            if (!self || !self->alive_.load()) {
              return;
            }
            self->publishStatus();
          },
          tick_cb_group_, node_interfaces_.node_base.get(),
          node_interfaces_.node_timers.get(), false);
    }

    // 首次发布初始状态快照（例如运行前 running=false）
    publishStatus();
  }

  // 启动状态机与桥接定时器并发布状态快照
  easy_sm::core::ErrorCode start() {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    if (!alive_.load()) {
      return easy_sm::core::ErrorCode::NotStarted;
    }
    // 调用核心引擎启动状态机
    const easy_sm::core::ErrorCode rc = sm_->start();
    if (rc == easy_sm::core::ErrorCode::Ok ||
        rc == easy_sm::core::ErrorCode::AlreadyStarted) {
      if (tick_timer_) {
        tick_timer_->reset();
      }
      if (status_timer_) {
        status_timer_->reset();
      }
      publishStatus();
    }
    return rc;
  }

  // 停止桥接定时器与状态机，清理挂起外部请求并发布最新状态快照
  easy_sm::core::ErrorCode stop() {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    beginStopDrainGuard();
    if (tick_timer_) {
      tick_timer_->cancel();
    }
    if (status_timer_) {
      status_timer_->cancel();
    }
    // 停止核心状态机引擎
    const easy_sm::core::ErrorCode rc = sm_->stop();
    abortActiveExecuteGoal(easy_sm::core::ErrorCode::NotStarted,
                           "StateMachine stopped", true);
    flushPendingSwitchesOnStop(easy_sm::core::ErrorCode::NotStarted,
                               "StateMachine stopped", true);
    publishStatus();
    return rc;
  }

  // 停止并重置状态机，清理挂起请求后发布最新状态快照
  easy_sm::core::ErrorCode reset() {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    beginStopDrainGuard();
    if (tick_timer_) {
      tick_timer_->cancel();
    }
    if (status_timer_) {
      status_timer_->cancel();
    }
    // 重置核心状态机引擎
    const easy_sm::core::ErrorCode rc = sm_->reset();
    abortActiveExecuteGoal(easy_sm::core::ErrorCode::NotStarted,
                           "StateMachine reset", true);
    flushPendingSwitchesOnStop(easy_sm::core::ErrorCode::NotStarted,
                               "StateMachine reset", true);
    publishStatus();
    return rc;
  }

  // 停机清理：注销观测器、取消定时器并安全终结外部服务与动作请求
  void shutdown() {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    if (!alive_.exchange(false)) {
      return;
    }
    beginStopDrainGuard();
    if (tick_timer_) {
      tick_timer_->cancel();
    }
    if (status_timer_) {
      status_timer_->cancel();
    }
    if (observer_ && sm_) {
      sm_->removeObserver(observer_);
    }
    if (sm_ && sm_->isRunning()) {
      (void)sm_->stop();
    }
    abortActiveExecuteGoal(easy_sm::core::ErrorCode::NotStarted,
                           "Bridge shutting down", true);
    flushPendingSwitchesOnStop(easy_sm::core::ErrorCode::NotStarted,
                               "Bridge shutting down", true);
  }

  // 构建当前状态机完整状态快照消息
  easy_sm_msgs::msg::StateMachineStatus buildStatusSnapshot() const {
    // 待填充的状态机状态消息对象
    easy_sm_msgs::msg::StateMachineStatus msg;
    msg.name = sm_->name();
    msg.running = sm_->isRunning();
    msg.state.leaf_state = sm_->currentLeafState();
    msg.state.active_path = sm_->activeStatePath();
    // 当前状态驻留时间（秒）
    const double dwell_sec =
        std::chrono::duration<double>(sm_->timeInState()).count();
    msg.state.time_in_state_sec = (dwell_sec >= 0.0) ? dwell_sec : 0.0;
    msg.state.is_preempting = sm_->isPreempting();
    msg.available_events = sm_->availableEvents();
    return msg;
  }

  // 线程安全发布最新 ~/status 快照消息
  void publishStatus() {
    if (!alive_.load() || !rclcpp::ok() || !status_pub_) {
      return;
    }
    std::lock_guard<std::mutex> lock(publish_mutex_);
    if (!alive_.load() || !rclcpp::ok()) {
      return;
    }
    status_pub_->publish(buildStatusSnapshot());
  }

  // 将核心转移审计记录发布到 ~/transitions 话题
  void publishTransitionRecord(
      const easy_sm::core::TransitionRecord& record) {
    if (!alive_.load() || !rclcpp::ok() || !transitions_pub_) {
      return;
    }
    // 待发布的转移事件消息对象
    easy_sm_msgs::msg::TransitionEvent msg;
    msg.stamp = toRosTimeMsg(record.timestamp, node_interfaces_.node_clock);
    msg.from_state = record.from_leaf;
    msg.to_state = record.to_leaf;
    msg.event_id = record.event_id;
    msg.reason = record.reason;
    msg.accepted = record.accepted;

    std::lock_guard<std::mutex> lock(publish_mutex_);
    if (!alive_.load() || !rclcpp::ok()) {
      return;
    }
    transitions_pub_->publish(msg);
  }

  // 将 LifecycleNode 各生命周期回调绑定至桥接器
  void bindLifecycleNode(
      const rclcpp_lifecycle::LifecycleNode::SharedPtr& lifecycle_node) {
    if (!lifecycle_node) {
      throw std::invalid_argument("LifecycleNode pointer must not be null");
    }
    // 指向当前桥接实现的弱引用，防止节点回调悬垂
    const std::weak_ptr<Impl> weak_self = weak_from_this();

    lifecycle_node->register_on_configure(
        [weak_self](const rclcpp_lifecycle::State&) {
          // 提升弱引用检查存活并发布状态快照
          const std::shared_ptr<Impl> self = weak_self.lock();
          if (!self || !self->alive_.load()) {
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::
                FAILURE;
          }
          self->publishStatus();
          return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::
              SUCCESS;
        });

    lifecycle_node->register_on_activate(
        [weak_self](const rclcpp_lifecycle::State&) {
          // 提升弱引用启动状态机引擎
          const std::shared_ptr<Impl> self = weak_self.lock();
          if (!self || !self->alive_.load()) {
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::
                FAILURE;
          }
          // 启动核心状态机并检查返回码
          const easy_sm::core::ErrorCode rc = self->start();
          if (rc == easy_sm::core::ErrorCode::Ok ||
              rc == easy_sm::core::ErrorCode::AlreadyStarted) {
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::
                SUCCESS;
          }
          return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::
              FAILURE;
        });

    lifecycle_node->register_on_deactivate(
        [weak_self](const rclcpp_lifecycle::State&) {
          // 提升弱引用停止状态机引擎
          const std::shared_ptr<Impl> self = weak_self.lock();
          if (!self || !self->alive_.load()) {
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::
                FAILURE;
          }
          // 停止核心状态机并检查返回码
          const easy_sm::core::ErrorCode rc = self->stop();
          if (rc == easy_sm::core::ErrorCode::Ok ||
              rc == easy_sm::core::ErrorCode::NotStarted) {
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::
                SUCCESS;
          }
          return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::
              FAILURE;
        });

    lifecycle_node->register_on_cleanup(
        [weak_self](const rclcpp_lifecycle::State&) {
          // 提升弱引用重置状态机引擎
          const std::shared_ptr<Impl> self = weak_self.lock();
          if (!self || !self->alive_.load()) {
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::
                FAILURE;
          }
          // 重置核心状态机并检查返回码
          const easy_sm::core::ErrorCode rc = self->reset();
          if (rc == easy_sm::core::ErrorCode::Ok) {
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::
                SUCCESS;
          }
          return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::
              FAILURE;
        });

    lifecycle_node->register_on_shutdown(
        [weak_self](const rclcpp_lifecycle::State&) {
          // 提升弱引用安全停止状态机引擎
          const std::shared_ptr<Impl> self = weak_self.lock();
          if (!self || !self->alive_.load()) {
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::
                SUCCESS;
          }
          (void)self->stop();
          return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::
              SUCCESS;
        });
  }

  // 获取受控核心状态机共享指针
  std::shared_ptr<easy_sm::core::StateMachine> stateMachine() const noexcept {
    return sm_;
  }

  // 获取当前桥接器配置选项
  const BridgeOptions& options() const noexcept { return options_; }

 private:
  // 处理 ~/post_event 服务请求
  void handlePostEvent(
      const std::shared_ptr<easy_sm_msgs::srv::PostEvent::Request>& req,
      const std::shared_ptr<easy_sm_msgs::srv::PostEvent::Response>& resp) {
    if (!sm_->isRunning()) {
      resp->accepted = false;
      resp->error_code = toMsgErrorCode(easy_sm::core::ErrorCode::NotStarted);
      resp->message = "StateMachine is not running";
      return;
    }
    if (req->event_id.empty()) {
      resp->accepted = false;
      resp->error_code =
          toMsgErrorCode(easy_sm::core::ErrorCode::InvalidArgument);
      resp->message = "event_id must not be empty";
      return;
    }
    if (req->priority >
        easy_sm_msgs::srv::PostEvent::Request::PRIORITY_CRITICAL) {
      resp->accepted = false;
      resp->error_code =
          toMsgErrorCode(easy_sm::core::ErrorCode::InvalidArgument);
      resp->message = "priority is out of valid range [0, 3]";
      return;
    }

    // 构造核心事件对象及可选参数载荷
    easy_sm::core::Event ev = easy_sm::core::Event::make(
        req->event_id,
        static_cast<easy_sm::core::EventPriority>(req->priority),
        "ros_service:post_event");
    if (!req->params.empty()) {
      // 为本次事件创建独立载荷黑板
      std::shared_ptr<easy_sm::core::Blackboard> payload_bb =
          easy_sm::core::Blackboard::createRoot();
      // 解析错误信息文本
      std::string err_msg;
      if (!applyKeyValuesToBlackboard(req->params, *payload_bb, &err_msg)) {
        resp->accepted = false;
        resp->error_code =
            toMsgErrorCode(easy_sm::core::ErrorCode::InvalidArgument);
        resp->message = err_msg;
        return;
      }
      ev.payload = std::move(payload_bb);
    }

    // 投递事件到核心状态机优先级队列
    const easy_sm::core::ErrorCode rc = sm_->postEvent(ev);
    resp->accepted = (rc == easy_sm::core::ErrorCode::Ok);
    resp->error_code = toMsgErrorCode(rc);
    resp->message = easy_sm::core::errorCodeToString(rc);
  }

  // 处理 ~/switch_task 延迟响应服务请求，杜绝任何执行器回调线程阻塞死锁
  void handleSwitchTaskDeferred(
      std::shared_ptr<rclcpp::Service<SwitchTaskSrv>> service,
      std::shared_ptr<rmw_request_id_t> request_header,
      std::shared_ptr<SwitchTaskSrv::Request> req) {
    // 构造返回给客户端的响应对象
    SwitchTaskSrv::Response resp;
    resp.previous_state = sm_->currentLeafState();

    if (!sm_->isRunning()) {
      resp.accepted = false;
      resp.error_code = toMsgErrorCode(easy_sm::core::ErrorCode::NotStarted);
      resp.message = "StateMachine is not running";
      if (rclcpp::ok()) {
        service->send_response(*request_header, resp);
      }
      return;
    }
    if (req->target_state.empty()) {
      resp.accepted = false;
      resp.error_code =
          toMsgErrorCode(easy_sm::core::ErrorCode::InvalidArgument);
      resp.message = "target_state must not be empty";
      if (rclcpp::ok()) {
        service->send_response(*request_header, resp);
      }
      return;
    }
    if (req->preempt_policy >
        SwitchTaskSrv::Request::PREEMPT_FORCE_IMMEDIATE) {
      resp.accepted = false;
      resp.error_code =
          toMsgErrorCode(easy_sm::core::ErrorCode::InvalidArgument);
      resp.message = "preempt_policy is out of valid range [0, 2]";
      if (rclcpp::ok()) {
        service->send_response(*request_header, resp);
      }
      return;
    }

    // 可选任务参数载荷黑板
    std::shared_ptr<easy_sm::core::Blackboard> params_bb;
    if (!req->params.empty()) {
      params_bb = easy_sm::core::Blackboard::createRoot();
      // 参数解析错误信息
      std::string err_msg;
      if (!applyKeyValuesToBlackboard(req->params, *params_bb, &err_msg)) {
        resp.accepted = false;
        resp.error_code =
            toMsgErrorCode(easy_sm::core::ErrorCode::InvalidArgument);
        resp.message = err_msg;
        if (rclcpp::ok()) {
          service->send_response(*request_header, resp);
        }
        return;
      }
    }

    // 提交异步任务切换请求并获取回执 Future
    std::future<easy_sm::core::ErrorCode> fut = sm_->switchTaskAsync(
        req->target_state,
        static_cast<easy_sm::core::PreemptPolicy>(req->preempt_policy),
        std::move(params_bb), req->reason);

    // 若核心引擎立即同步结算（例如目标不存在或禁止直接切换），立即发送响应
    if (fut.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      // 读取已结算的错误码
      const easy_sm::core::ErrorCode rc = fut.get();
      resp.accepted = (rc == easy_sm::core::ErrorCode::Ok);
      resp.error_code = toMsgErrorCode(rc);
      resp.message = easy_sm::core::errorCodeToString(rc);
      if (rclcpp::ok()) {
        service->send_response(*request_header, resp);
      }
      return;
    }

    // 将未结算请求放入待轮询列表，由墙钟定时器线程在推进 tick 后回传响应
    PendingSwitchRequest pending;
    pending.service = service;
    pending.request_header = request_header;
    pending.future = std::move(fut);
    pending.previous_state = resp.previous_state;
    pending.target_state = req->target_state;

    // 在持有锁期间二次核验停机状态与运行标志，防止 stop()/reset() 取消定时器后遗留悬垂请求
    bool stopped_during_submit = false;
    {
      std::lock_guard<std::mutex> lock(pending_switches_mutex_);
      if (!alive_.load() || active_stops_switch_ > 0 || !sm_->isRunning()) {
        stopped_during_submit = true;
      } else {
        pending_switches_.push_back(std::move(pending));
      }
    }
    if (stopped_during_submit) {
      easy_sm::core::ErrorCode final_code =
          easy_sm::core::ErrorCode::NotStarted;
      if (pending.future.valid() &&
          pending.future.wait_for(std::chrono::seconds(0)) ==
              std::future_status::ready) {
        final_code = pending.future.get();
      }
      resp.accepted = (final_code == easy_sm::core::ErrorCode::Ok);
      resp.error_code = toMsgErrorCode(final_code);
      resp.message = "StateMachine is not running";
      if (rclcpp::ok() && service && request_header) {
        service->send_response(*request_header, resp);
      }
    }
  }

  // 处理 ~/get_status 查询服务请求
  void handleGetStatus(
      const std::shared_ptr<easy_sm_msgs::srv::GetStatus::Request>& req,
      const std::shared_ptr<easy_sm_msgs::srv::GetStatus::Response>& resp) {
    resp->status = buildStatusSnapshot();
    if (req->include_blackboard && sm_->blackboard()) {
      resp->blackboard_summary = blackboardToKeyValues(*sm_->blackboard());
    } else {
      resp->blackboard_summary.clear();
    }
  }

  // 处理 ~/list_states 拓扑查询服务请求
  void handleListStates(
      const std::shared_ptr<easy_sm_msgs::srv::ListStates::Request>& req,
      const std::shared_ptr<easy_sm_msgs::srv::ListStates::Response>& resp) {
    resp->states = sm_->registeredStates();
    if (req->graph_format.empty() || req->graph_format == "mermaid") {
      // Mermaid 拓扑导出器实例
      const easy_sm::core::MermaidExporter exporter;
      resp->graph_text = sm_->exportGraph(exporter);
    } else if (req->graph_format == "dot") {
      // Graphviz DOT 拓扑导出器实例
      const easy_sm::core::DotExporter exporter;
      resp->graph_text = sm_->exportGraph(exporter);
    } else {
      RCLCPP_WARN(node_interfaces_.node_logging->get_logger(),
                  "Unsupported graph_format requested in ~/list_states: %s",
                  req->graph_format.c_str());
      resp->graph_text.clear();
    }
  }

  // 校验 ~/execute_task Action 目标请求（非阻塞）
  rclcpp_action::GoalResponse handleExecuteGoal(
      std::shared_ptr<const ExecuteTaskAction::Goal> goal) {
    if (!goal || !sm_->isRunning() || goal->target_state.empty()) {
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (!std::isfinite(goal->timeout_sec) || goal->timeout_sec < 0.0f) {
      return rclcpp_action::GoalResponse::REJECT;
    }

    // 检查目标状态是否已在状态机注册表中
    const std::vector<easy_sm::core::StateId> states = sm_->registeredStates();
    if (std::find(states.begin(), states.end(), goal->target_state) ==
        states.end()) {
      return rclcpp_action::GoalResponse::REJECT;
    }

    // 预校验参数 KeyValue 列表格式是否合法
    if (!goal->params.empty()) {
      // 临时校验用黑板对象
      std::shared_ptr<easy_sm::core::Blackboard> validate_bb =
          easy_sm::core::Blackboard::createRoot();
      if (!applyKeyValuesToBlackboard(goal->params, *validate_bb, nullptr)) {
        return rclcpp_action::GoalResponse::REJECT;
      }
    }

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // 受理 ~/execute_task Action 目标并启动非阻塞任务切换追踪
  void handleExecuteAccepted(std::shared_ptr<ExecuteGoalHandle> goal_handle) {
    if (!goal_handle) {
      return;
    }
    // 目标请求只读指针
    const std::shared_ptr<const ExecuteTaskAction::Goal> goal =
        goal_handle->get_goal();

    // 构造任务参数载荷黑板
    std::shared_ptr<easy_sm::core::Blackboard> params_bb;
    if (!goal->params.empty()) {
      params_bb = easy_sm::core::Blackboard::createRoot();
      (void)applyKeyValuesToBlackboard(goal->params, *params_bb, nullptr);
    }

    // 暂存需要被新目标抢占取代的旧活跃目标句柄
    std::shared_ptr<ExecuteGoalHandle> superseded_goal;
    // 旧目标被取代时的状态快照
    std::string superseded_leaf = sm_->currentLeafState();
    // 若受理时桥接器正在停止或状态机未运行，立即安全中止避免客户永久挂起
    bool reject_stopped = false;

    // 先登记活跃目标再投递 switchTaskAsync，防止定时器线程抢先触发转移导致观测漏记
    {
      std::lock_guard<std::mutex> lock(execute_mutex_);
      if (!alive_.load() || active_stops_execute_ > 0 || !sm_->isRunning()) {
        reject_stopped = true;
      } else {
        if (active_execute_goal_.goal_handle != nullptr) {
          superseded_goal = std::move(active_execute_goal_.goal_handle);
        }
        active_execute_goal_ = ActiveExecuteGoal();
        active_execute_goal_.goal_handle = goal_handle;
        active_execute_goal_.target_state = goal->target_state;
        active_execute_goal_.timeout_sec = goal->timeout_sec;
        active_execute_goal_.start_time = std::chrono::steady_clock::now();
      }
    }

    if (reject_stopped) {
      if (rclcpp::ok()) {
        auto res = std::make_shared<ExecuteTaskAction::Result>();
        res->success = false;
        res->final_state = superseded_leaf;
        res->error_code =
            toMsgErrorCode(easy_sm::core::ErrorCode::NotStarted);
        res->message = "StateMachine is not running";
        std::lock_guard<std::mutex> ops_lock(goal_ops_mutex_);
        if (goal_handle->is_active()) {
          goal_handle->abort(res);
        }
      }
      return;
    }

    if (superseded_goal != nullptr) {
      // 构造被抢占取代的旧目标中止结果
      auto res = std::make_shared<ExecuteTaskAction::Result>();
      res->success = false;
      res->final_state = superseded_leaf;
      res->error_code =
          toMsgErrorCode(easy_sm::core::ErrorCode::PreemptRejected);
      res->message = "Superseded by new ExecuteTask goal";
      if (rclcpp::ok()) {
        std::lock_guard<std::mutex> ops_lock(goal_ops_mutex_);
        if (superseded_goal->is_active()) {
          superseded_goal->abort(res);
        }
      }
    }

    // 发起异步任务切换并绑定回执 Future
    std::shared_future<easy_sm::core::ErrorCode> sw_future =
        sm_->switchTaskAsync(goal->target_state,
                             easy_sm::core::PreemptPolicy::Graceful,
                             std::move(params_bb), "execute_task")
            .share();

    // 若异步切换已立即同步结算为错误码，则直接移除并中止目标
    if (sw_future.wait_for(std::chrono::seconds(0)) ==
        std::future_status::ready) {
      const easy_sm::core::ErrorCode sw_rc = sw_future.get();
      if (sw_rc != easy_sm::core::ErrorCode::Ok) {
        std::shared_ptr<ExecuteGoalHandle> abort_gh;
        {
          std::lock_guard<std::mutex> lock(execute_mutex_);
          if (active_execute_goal_.goal_handle == goal_handle) {
            abort_gh = std::move(active_execute_goal_.goal_handle);
            active_execute_goal_ = ActiveExecuteGoal();
          }
        }
        if (abort_gh && rclcpp::ok()) {
          auto res = std::make_shared<ExecuteTaskAction::Result>();
          res->success = false;
          res->final_state = sm_->currentLeafState();
          res->error_code = toMsgErrorCode(sw_rc);
          res->message = easy_sm::core::errorCodeToString(sw_rc);
          std::lock_guard<std::mutex> ops_lock(goal_ops_mutex_);
          if (abort_gh->is_active()) {
            abort_gh->abort(res);
          }
        }
        return;
      }
    }

    // 若在切换发起期间发生停止，同样确保未遗留孤立目标句柄
    std::shared_ptr<ExecuteGoalHandle> late_abort_gh;
    {
      std::lock_guard<std::mutex> lock(execute_mutex_);
      if (active_execute_goal_.goal_handle == goal_handle) {
        if (!alive_.load() || active_stops_execute_ > 0 || !sm_->isRunning()) {
          late_abort_gh = std::move(active_execute_goal_.goal_handle);
          active_execute_goal_ = ActiveExecuteGoal();
        } else {
          active_execute_goal_.switch_future = std::move(sw_future);
        }
      }
    }
    if (late_abort_gh && rclcpp::ok()) {
      auto res = std::make_shared<ExecuteTaskAction::Result>();
      res->success = false;
      res->final_state = sm_->currentLeafState();
      res->error_code = toMsgErrorCode(easy_sm::core::ErrorCode::NotStarted);
      res->message = "StateMachine stopped during goal acceptance";
      std::lock_guard<std::mutex> ops_lock(goal_ops_mutex_);
      if (late_abort_gh->is_active()) {
        late_abort_gh->abort(res);
      }
    }
  }

  // 在观测到状态进入时标记 ExecuteTask 目标状态已实际激活
  void handleObserverStateEnter(const easy_sm::core::StateId& state_id) {
    std::lock_guard<std::mutex> lock(execute_mutex_);
    if (!active_execute_goal_.goal_handle ||
        active_execute_goal_.has_terminal_outcome) {
      return;
    }
    if (state_id == active_execute_goal_.target_state) {
      active_execute_goal_.target_entered = true;
      active_execute_goal_.in_target_state = true;
      active_execute_goal_.target_exited = false;
    }
  }

  // 在观测到状态退出时记录 ExecuteTask 目标状态已退出（复合状态内部子转移不会触发此分支）
  void handleObserverStateExit(const easy_sm::core::StateId& state_id) {
    std::lock_guard<std::mutex> lock(execute_mutex_);
    if (!active_execute_goal_.goal_handle ||
        active_execute_goal_.has_terminal_outcome) {
      return;
    }
    if (state_id == active_execute_goal_.target_state &&
        active_execute_goal_.target_entered) {
      active_execute_goal_.in_target_state = false;
      active_execute_goal_.target_exited = true;
    }
  }

  // 在观测到状态转移时同步更新 ExecuteTask 活跃目标终结态（支持单步瞬时完成任务）
  void handleObserverTransition(
      const easy_sm::core::TransitionRecord& record) {
    if (!record.accepted) {
      return;
    }

    std::lock_guard<std::mutex> lock(execute_mutex_);
    if (!active_execute_goal_.goal_handle ||
        active_execute_goal_.has_terminal_outcome) {
      return;
    }

    // 只有当目标状态已经在本轮执行中进入并随后退出时，才结算终结事件
    if (!active_execute_goal_.target_entered ||
        !active_execute_goal_.target_exited) {
      return;
    }

    active_execute_goal_.has_terminal_outcome = true;
    active_execute_goal_.final_state = record.to_leaf;

    if (record.event_id == easy_sm::core::builtin::kEventStateSucceeded) {
      active_execute_goal_.succeeded = true;
      active_execute_goal_.error_code = easy_sm::core::ErrorCode::Ok;
      active_execute_goal_.message = "Task succeeded";
    } else if (record.event_id == easy_sm::core::builtin::kEventStateTimeout) {
      active_execute_goal_.succeeded = false;
      active_execute_goal_.error_code = easy_sm::core::ErrorCode::Timeout;
      active_execute_goal_.message = "Task state timed out";
    } else if (record.event_id == easy_sm::core::builtin::kEventStateFailed) {
      active_execute_goal_.succeeded = false;
      active_execute_goal_.error_code = easy_sm::core::ErrorCode::InternalError;
      active_execute_goal_.message = "Task state failed";
    } else if (record.event_id == easy_sm::core::builtin::kEventSwitchTask) {
      active_execute_goal_.succeeded = false;
      active_execute_goal_.error_code =
          easy_sm::core::ErrorCode::PreemptRejected;
      active_execute_goal_.message = "Task preempted by switch_task";
    } else {
      active_execute_goal_.succeeded = false;
      active_execute_goal_.error_code =
          easy_sm::core::ErrorCode::PreemptRejected;
      active_execute_goal_.message =
          "Task exited via event: " + record.event_id;
    }
  }

  // 在观测到核心状态超时时配合记录动作超时上下文
  void handleObserverTimeout(const easy_sm::core::StateId& state_id) {
    std::lock_guard<std::mutex> lock(execute_mutex_);
    if (!active_execute_goal_.goal_handle ||
        active_execute_goal_.has_terminal_outcome) {
      return;
    }
    if (state_id == active_execute_goal_.target_state) {
      active_execute_goal_.target_entered = true;
    }
  }

  // 墙钟定时器周期回调：推进 tick（可选）、结算延迟 switch_task 并驱动 ExecuteTask
  void onTickTimer(bool advance_sm_tick) {
    if (advance_sm_tick && sm_->isRunning()) {
      // 记录本轮 tick 前的叶子状态，用于快照更新后即时同步 ~/status
      const std::string before_leaf = sm_->currentLeafState();
      (void)sm_->tick();
      if (sm_->currentLeafState() != before_leaf) {
        publishStatus();
      }
    }
    pollPendingSwitches();
    processActiveExecuteGoal();
  }

  // 轮询已结算的异步 ~/switch_task 请求并在锁外发送 ROS 响应
  void pollPendingSwitches() {
    // 本轮已就绪待发送响应的请求集合
    std::vector<PendingSwitchRequest> ready_items;
    {
      std::lock_guard<std::mutex> lock(pending_switches_mutex_);
      // 保留尚未完成的请求列表
      std::vector<PendingSwitchRequest> still_pending;
      still_pending.reserve(pending_switches_.size());
      for (auto& item : pending_switches_) {
        if (item.future.wait_for(std::chrono::seconds(0)) ==
            std::future_status::ready) {
          ready_items.push_back(std::move(item));
        } else {
          still_pending.push_back(std::move(item));
        }
      }
      pending_switches_ = std::move(still_pending);
    }

    for (auto& item : ready_items) {
      if (!rclcpp::ok() || !item.service || !item.request_header) {
        continue;
      }
      // 核心切换结果错误码
      const easy_sm::core::ErrorCode rc = item.future.get();
      // 待回传给服务调用方的响应消息
      SwitchTaskSrv::Response resp;
      resp.accepted = (rc == easy_sm::core::ErrorCode::Ok);
      resp.previous_state = item.previous_state;
      resp.error_code = toMsgErrorCode(rc);
      resp.message = easy_sm::core::errorCodeToString(rc);
      item.service->send_response(*item.request_header, resp);
    }
  }

  // 停止或销毁时清理全部尚未完成的延迟 ~/switch_task 请求
  void flushPendingSwitchesOnStop(easy_sm::core::ErrorCode code,
                                  const std::string& message,
                                  bool end_stop_guard = false) {  // 是否递减停机保护计数
    // 移出的待清理请求列表
    std::vector<PendingSwitchRequest> to_flush;
    {
      std::lock_guard<std::mutex> lock(pending_switches_mutex_);
      if (end_stop_guard && active_stops_switch_ > 0) {
        --active_stops_switch_;
      }
      to_flush = std::move(pending_switches_);
      pending_switches_.clear();
    }
    for (auto& item : to_flush) {
      if (!rclcpp::ok() || !item.service || !item.request_header) {
        continue;
      }
      // 读取实际错误码（若 future 已由 stop() 结算则优先使用）
      easy_sm::core::ErrorCode final_code = code;
      if (item.future.valid() &&
          item.future.wait_for(std::chrono::seconds(0)) ==
              std::future_status::ready) {
        final_code = item.future.get();
      }
      // 构造拒绝响应消息
      SwitchTaskSrv::Response resp;
      resp.accepted = false;
      resp.previous_state = item.previous_state;
      resp.error_code = toMsgErrorCode(final_code);
      resp.message = message;
      item.service->send_response(*item.request_header, resp);
    }
  }

  // 非阻塞推进并结算当前活跃的 ~/execute_task Action 目标
  void processActiveExecuteGoal() {
    // 待发送的反馈消息指针
    std::shared_ptr<ExecuteTaskAction::Feedback> fb_to_publish;
    // 待操作的目标句柄副本
    std::shared_ptr<ExecuteGoalHandle> gh;
    // 是否需要立即结束目标
    bool finish_now = false;
    // 结束动作分类（0=成功, 1=取消, 2=中止）
    int finish_kind = 2;
    // 待回传的最终结果指针
    std::shared_ptr<ExecuteTaskAction::Result> final_result;
    // 取消后可选回退目标状态
    std::string fallback_state;

    {
      std::lock_guard<std::mutex> lock(execute_mutex_);
      if (!active_execute_goal_.goal_handle) {
        return;
      }
      gh = active_execute_goal_.goal_handle;

      // 优先检查客户端是否发起了取消请求
      if (gh->is_canceling()) {
        finish_now = true;
        finish_kind = 1;
        final_result = std::make_shared<ExecuteTaskAction::Result>();
        final_result->success = false;
        final_result->final_state = sm_->currentLeafState();
        final_result->error_code =
            toMsgErrorCode(easy_sm::core::ErrorCode::PreemptRejected);
        final_result->message = "ExecuteTask canceled by client";
        fallback_state = options_.cancel_fallback_state;
        active_execute_goal_ = ActiveExecuteGoal();
      } else if (!active_execute_goal_.switch_settled &&
                 active_execute_goal_.switch_future.valid() &&
                 active_execute_goal_.switch_future.wait_for(
                     std::chrono::seconds(0)) == std::future_status::ready) {
        // 读取切换任务 Future 的执行结果
        const easy_sm::core::ErrorCode sw_rc =
            active_execute_goal_.switch_future.get();
        active_execute_goal_.switch_settled = true;
        if (sw_rc != easy_sm::core::ErrorCode::Ok) {
          finish_now = true;
          finish_kind = 2;
          final_result = std::make_shared<ExecuteTaskAction::Result>();
          final_result->success = false;
          final_result->final_state = sm_->currentLeafState();
          final_result->error_code = toMsgErrorCode(sw_rc);
          final_result->message = easy_sm::core::errorCodeToString(sw_rc);
          active_execute_goal_ = ActiveExecuteGoal();
        } else {
          active_execute_goal_.target_entered = true;
        }
      }

      // 若已捕获核心状态机的终结转移事件，立即按对应结果结算动作
      if (!finish_now && active_execute_goal_.has_terminal_outcome) {
        finish_now = true;
        final_result = std::make_shared<ExecuteTaskAction::Result>();
        final_result->success = active_execute_goal_.succeeded;
        final_result->final_state = active_execute_goal_.final_state;
        final_result->error_code =
            toMsgErrorCode(active_execute_goal_.error_code);
        final_result->message = active_execute_goal_.message;
        if (active_execute_goal_.succeeded) {
          finish_kind = 0;
          fb_to_publish = std::make_shared<ExecuteTaskAction::Feedback>();
          // 读取状态快照作为最终进度反馈
          const easy_sm_msgs::msg::StateMachineStatus snap =
              buildStatusSnapshot();
          fb_to_publish->current_state = snap.state;
          fb_to_publish->progress = 1.0f;
        } else {
          finish_kind = 2;
        }
        active_execute_goal_ = ActiveExecuteGoal();
      }

      // 若状态机意外停止则中止动作
      if (!finish_now && !sm_->isRunning()) {
        finish_now = true;
        finish_kind = 2;
        final_result = std::make_shared<ExecuteTaskAction::Result>();
        final_result->success = false;
        final_result->final_state = sm_->currentLeafState();
        final_result->error_code =
            toMsgErrorCode(easy_sm::core::ErrorCode::NotStarted);
        final_result->message = "StateMachine stopped during execution";
        active_execute_goal_ = ActiveExecuteGoal();
      }

      // 检查动作墙钟执行超时阈值
      if (!finish_now && active_execute_goal_.timeout_sec > 0.0f) {
        // 已经历的墙钟秒数
        const double elapsed_sec = std::chrono::duration<double>(
                                       std::chrono::steady_clock::now() -
                                       active_execute_goal_.start_time)
                                       .count();
        if (elapsed_sec >=
            static_cast<double>(active_execute_goal_.timeout_sec)) {
          finish_now = true;
          finish_kind = 2;
          final_result = std::make_shared<ExecuteTaskAction::Result>();
          final_result->success = false;
          final_result->final_state = sm_->currentLeafState();
          final_result->error_code =
              toMsgErrorCode(easy_sm::core::ErrorCode::Timeout);
          final_result->message = "ExecuteTask timed out";
          active_execute_goal_ = ActiveExecuteGoal();
        }
      }

      // 未终结时生成周期进度反馈
      if (!finish_now) {
        fb_to_publish = std::make_shared<ExecuteTaskAction::Feedback>();
        // 读取当前状态快照填充反馈
        const easy_sm_msgs::msg::StateMachineStatus snap =
            buildStatusSnapshot();
        fb_to_publish->current_state = snap.state;
        if (active_execute_goal_.timeout_sec > 0.0f) {
          // 按已耗时占超时比例估算进度并钳位在 [0.0, 0.99]
          const double elapsed_sec = std::chrono::duration<double>(
                                         std::chrono::steady_clock::now() -
                                         active_execute_goal_.start_time)
                                         .count();
          // 归一化进度比例
          const float ratio = static_cast<float>(
              elapsed_sec /
              static_cast<double>(active_execute_goal_.timeout_sec));
          fb_to_publish->progress =
              std::max(0.0f, std::min(0.99f, ratio));
        } else {
          fb_to_publish->progress = 0.5f;
        }
      }
    }

    if (gh && rclcpp::ok()) {
      std::lock_guard<std::mutex> ops_lock(goal_ops_mutex_);
      if (fb_to_publish && gh->is_executing()) {
        gh->publish_feedback(fb_to_publish);
      }
      if (finish_now && gh->is_active()) {
        if (finish_kind == 0) {
          gh->succeed(final_result);
        } else if (finish_kind == 1) {
          gh->canceled(final_result);
        } else {
          gh->abort(final_result);
        }
      }
    }

    if (finish_now && finish_kind == 1 && !fallback_state.empty() &&
        sm_->isRunning()) {
      (void)sm_->switchTaskAsync(
          fallback_state, easy_sm::core::PreemptPolicy::Graceful, nullptr,
          "execute_task_canceled");
    }
  }

  // 在停止或销毁前原子升高停机排空保护计数，阻塞并发受理的动作与延迟切换写入队列
  void beginStopDrainGuard() {
    {
      std::lock_guard<std::mutex> lock(execute_mutex_);
      ++active_stops_execute_;
    }
    {
      std::lock_guard<std::mutex> lock(pending_switches_mutex_);
      ++active_stops_switch_;
    }
  }

  // 在停止或销毁时强制中止当前活跃的 ExecuteTask 目标
  void abortActiveExecuteGoal(easy_sm::core::ErrorCode code,
                              const std::string& message,
                              bool end_stop_guard = false) {  // 是否递减停机保护计数
    // 移出的活跃目标句柄副本
    std::shared_ptr<ExecuteGoalHandle> gh;
    {
      std::lock_guard<std::mutex> lock(execute_mutex_);
      if (end_stop_guard && active_stops_execute_ > 0) {
        --active_stops_execute_;
      }
      gh = std::move(active_execute_goal_.goal_handle);
      active_execute_goal_ = ActiveExecuteGoal();
    }
    if (gh && rclcpp::ok()) {
      // 构造中止结果消息
      auto res = std::make_shared<ExecuteTaskAction::Result>();
      res->success = false;
      res->final_state = sm_->currentLeafState();
      res->error_code = toMsgErrorCode(code);
      res->message = message;
      std::lock_guard<std::mutex> ops_lock(goal_ops_mutex_);
      if (gh->is_active()) {
        gh->abort(res);
      }
    }
  }

  // ROS 2 节点九大核心接口集合
  RosNodeInterfaces node_interfaces_;

  // 受控核心状态机共享指针
  std::shared_ptr<easy_sm::core::StateMachine> sm_;

  // 桥接器配置选项
  BridgeOptions options_;

  // 规范化后的 ROS 命名空间前缀
  std::string prefix_;

  // 标记桥接器是否仍处于存活状态（防止析构后回调访问）
  std::atomic<bool> alive_{true};

  // 串行化 start/stop/reset/shutdown 生命周期操作的互斥锁
  std::mutex lifecycle_mutex_;

  // 保护话题并发发布的互斥锁
  mutable std::mutex publish_mutex_;

  // 保护观测器错误处理并发日志输出的互斥锁
  mutable std::mutex observer_mutex_;

  // 保护延迟 SwitchTask 请求列表与停机排空计数的互斥锁
  std::mutex pending_switches_mutex_;

  // 保护当前 ExecuteTask 动作目标上下文与停机排空计数的互斥锁
  std::mutex execute_mutex_;

  // 串行化 ServerGoalHandle 反馈发布与终结状态切换的互斥锁
  std::mutex goal_ops_mutex_;

  // 正在执行 stop/reset/shutdown 排空的 ExecuteTask 保护计数
  int active_stops_execute_{0};

  // 正在执行 stop/reset/shutdown 排空的 SwitchTask 保护计数
  int active_stops_switch_{0};

  // 注册到核心状态机的只读观测器实例
  std::shared_ptr<RosObserver> observer_;

  // 定时器专用回调组
  rclcpp::CallbackGroup::SharedPtr tick_cb_group_;

  // 服务端专用回调组
  rclcpp::CallbackGroup::SharedPtr service_cb_group_;

  // 动作服务端专用回调组
  rclcpp::CallbackGroup::SharedPtr action_cb_group_;

  // 状态机状态快照发布者（TransientLocal QoS）
  rclcpp::Publisher<easy_sm_msgs::msg::StateMachineStatus>::SharedPtr
      status_pub_;

  // 状态转移审计事件发布者
  rclcpp::Publisher<easy_sm_msgs::msg::TransitionEvent>::SharedPtr
      transitions_pub_;

  // ~/post_event 服务端指针
  rclcpp::Service<easy_sm_msgs::srv::PostEvent>::SharedPtr post_event_srv_;

  // ~/switch_task 延迟响应服务端指针
  rclcpp::Service<SwitchTaskSrv>::SharedPtr switch_task_srv_;

  // ~/get_status 服务端指针
  rclcpp::Service<easy_sm_msgs::srv::GetStatus>::SharedPtr get_status_srv_;

  // ~/list_states 服务端指针
  rclcpp::Service<easy_sm_msgs::srv::ListStates>::SharedPtr list_states_srv_;

  // ~/execute_task 动作服务端指针
  rclcpp_action::Server<ExecuteTaskAction>::SharedPtr execute_task_server_;

  // 墙钟周期 tick 定时器（支持在 /clock 暂停时持续调度事件与抢占）
  rclcpp::TimerBase::SharedPtr tick_timer_;

  // 墙钟状态快照定期发布定时器
  rclcpp::TimerBase::SharedPtr status_timer_;

  // 待轮询回传响应的延迟 SwitchTask 请求队列
  std::vector<PendingSwitchRequest> pending_switches_;

  // 当前正在执行的 ExecuteTask 动作目标追踪上下文
  ActiveExecuteGoal active_execute_goal_;
};

// 构造注入 RosClock 与 RosLogger 的核心状态机配置选项
easy_sm::core::StateMachineOptions
RosStateMachineBridge::makeStateMachineOptions(
    const RosNodeInterfaces& node_interfaces,
    std::string machine_name,
    std::size_t max_event_queue_size,
    bool allow_direct_task_switch) {
  if (!node_interfaces.isValid()) {
    throw std::invalid_argument(
        "RosNodeInterfaces must contain valid node interfaces");
  }
  // 填充好 ROS 时钟与日志器的核心配置对象
  easy_sm::core::StateMachineOptions opts;
  opts.name = std::move(machine_name);
  opts.max_event_queue_size = max_event_queue_size;
  opts.allow_direct_task_switch = allow_direct_task_switch;
  opts.clock = std::make_shared<RosClock>(node_interfaces);
  opts.logger = std::make_shared<RosLogger>(node_interfaces);
  return opts;
}

// 基于 rclcpp::Node 创建状态机桥接器
RosStateMachineBridge::RosStateMachineBridge(
    const rclcpp::Node::SharedPtr& node,
    std::shared_ptr<easy_sm::core::StateMachine> state_machine,
    BridgeOptions options)
    : RosStateMachineBridge(RosNodeInterfaces(node),
                            std::move(state_machine),
                            std::move(options)) {}

// 基于 rclcpp_lifecycle::LifecycleNode 创建状态机桥接器
RosStateMachineBridge::RosStateMachineBridge(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
    std::shared_ptr<easy_sm::core::StateMachine> state_machine,
    BridgeOptions options)
    : RosStateMachineBridge(RosNodeInterfaces(node),
                            std::move(state_machine),
                            std::move(options)) {
  if (impl_->options().auto_bind_lifecycle) {
    bindLifecycleNode(node);
  }
}

// 基于抽象节点接口聚合体创建状态机桥接器
RosStateMachineBridge::RosStateMachineBridge(
    RosNodeInterfaces node_interfaces,
    std::shared_ptr<easy_sm::core::StateMachine> state_machine,
    BridgeOptions options)
    : impl_(std::make_shared<Impl>(std::move(node_interfaces),
                                   std::move(state_machine),
                                   std::move(options))) {
  impl_->initialize();
}

// 析构函数，安全停止并销毁内部共享实现
RosStateMachineBridge::~RosStateMachineBridge() {
  if (impl_) {
    impl_->shutdown();
  }
}

// 启动状态机与桥接定时器
easy_sm::core::ErrorCode RosStateMachineBridge::start() {
  return impl_->start();
}

// 停止桥接定时器与状态机
easy_sm::core::ErrorCode RosStateMachineBridge::stop() { return impl_->stop(); }

// 停止并重置状态机
easy_sm::core::ErrorCode RosStateMachineBridge::reset() {
  return impl_->reset();
}

// 手动发布一次 ~/status 状态快照
void RosStateMachineBridge::publishStatus() { impl_->publishStatus(); }

// 绑定 LifecycleNode 生命周期回调到桥接器
void RosStateMachineBridge::bindLifecycleNode(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr& lifecycle_node) {
  impl_->bindLifecycleNode(lifecycle_node);
}

// 获取受控核心状态机共享指针
std::shared_ptr<easy_sm::core::StateMachine>
RosStateMachineBridge::stateMachine() const noexcept {
  return impl_->stateMachine();
}

// 获取当前桥接器配置选项
const BridgeOptions& RosStateMachineBridge::options() const noexcept {
  return impl_->options();
}

}  // 结束 ros 命名空间
}  // 结束 easy_sm 命名空间
