#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

namespace easy_sm {
namespace core {

// 状态唯一标识类型
using StateId = std::string;

// 事件唯一标识类型
using EventId = std::string;

// 状态执行世代号类型，用于区分不同状态实例并防止异步回调串扰
using ExecutionEpoch = std::uint64_t;

// 单调时钟时间点类型
using TimePoint = std::chrono::steady_clock::time_point;

// 时间间隔类型
using Duration = std::chrono::steady_clock::duration;

// 状态机操作错误码枚举
enum class ErrorCode : std::int32_t {
  // 操作成功
  Ok = 0,
  // 状态机尚未启动
  NotStarted,
  // 状态机已经处于运行状态
  AlreadyStarted,
  // 未找到指定状态
  StateNotFound,
  // 状态标识重复注册
  DuplicateState,
  // 状态层次结构无效（例如父状态不存在或存在环）
  InvalidHierarchy,
  // 状态转移被守卫或拦截器拒绝
  TransitionRejected,
  // 任务抢占请求被拒绝
  PreemptRejected,
  // 事件队列已满且新事件无法入队
  QueueFull,
  // 黑板读取时数据类型不匹配
  TypeMismatch,
  // 黑板中未找到指定键
  KeyNotFound,
  // 传入参数不合法
  InvalidArgument,
  // 操作或状态清理超时
  Timeout,
  // 状态机内部错误
  InternalError
};

// 事件调度优先级枚举
enum class EventPriority : std::uint8_t {
  // 低优先级事件
  Low = 0,
  // 普通优先级事件
  Normal = 1,
  // 高优先级事件
  High = 2,
  // 紧急优先级事件（如急停，优先出队且满队时可挤掉低优先级事件）
  Critical = 3
};

// 状态周期更新返回结果枚举
enum class UpdateResult : std::uint8_t {
  // 当前无需周期性推进
  Idle = 0,
  // 任务持续运行中
  Running,
  // 任务成功完成并自动触发内置成功事件
  Succeeded,
  // 任务执行失败并自动触发内置失败事件
  Failed
};

// 任务切换抢占策略枚举
enum class PreemptPolicy : std::uint8_t {
  // 当前任务不可立即打断时拒绝切换
  RejectIfBusy = 0,
  // 允许当前任务执行协作式异步清理后切换
  Graceful,
  // 忽略抢占检查与异步清理宽限期，立即强制切换
  ForceImmediate
};

// 抢占请求响应方式枚举
enum class PreemptAck : std::uint8_t {
  // 可立即退出当前状态
  Immediate = 0,
  // 需要进入异步清理微阶段等待资源释放
  AsyncCleanup
};

// 异步抢占清理进度状态枚举
enum class PreemptCleanupStatus : std::uint8_t {
  // 清理仍在进行中
  InProgress = 0,
  // 清理已完成，可以安全退出状态
  CleanedUp,
  // 清理过程失败
  Failed
};

// 复合状态历史恢复模式枚举
enum class HistoryMode : std::uint8_t {
  // 不记忆历史，每次进入默认初始子状态
  None = 0,
  // 浅历史模式，记忆直接子状态
  Shallow,
  // 深历史模式，记忆完整的叶子状态路径
  Deep
};

// 状态转移语义类型枚举
enum class TransitionKind : std::uint8_t {
  // 外部转移，退出源路径至最小公共祖先再进入目标路径
  External = 0,
  // 内部转移，不触发退出与进入回调，仅执行转移动作
  Internal,
  // 局部转移，父状态向内部子状态转移时不退出父状态自身
  Local
};

// 内置保留标识与内置事件常量命名空间
namespace builtin {

// 隐式根状态标识常量
constexpr const char* kRootStateId = "root";

// 状态执行成功自动触发的内置事件标识
constexpr const char* kEventStateSucceeded = "__sm.state.succeeded";

// 状态执行失败自动触发的内置事件标识
constexpr const char* kEventStateFailed = "__sm.state.failed";

// 状态驻留超时自动触发的内置事件标识
constexpr const char* kEventStateTimeout = "__sm.state.timeout";

// 任务切换内部命令事件标识
constexpr const char* kEventSwitchTask = "__sm.cmd.switch_task";

}  // 结束 builtin 命名空间

// 将错误码转换为可读描述字符串
inline const char* errorCodeToString(ErrorCode code) noexcept {
  switch (code) {
    case ErrorCode::Ok:
      return "Ok";
    case ErrorCode::NotStarted:
      return "NotStarted";
    case ErrorCode::AlreadyStarted:
      return "AlreadyStarted";
    case ErrorCode::StateNotFound:
      return "StateNotFound";
    case ErrorCode::DuplicateState:
      return "DuplicateState";
    case ErrorCode::InvalidHierarchy:
      return "InvalidHierarchy";
    case ErrorCode::TransitionRejected:
      return "TransitionRejected";
    case ErrorCode::PreemptRejected:
      return "PreemptRejected";
    case ErrorCode::QueueFull:
      return "QueueFull";
    case ErrorCode::TypeMismatch:
      return "TypeMismatch";
    case ErrorCode::KeyNotFound:
      return "KeyNotFound";
    case ErrorCode::InvalidArgument:
      return "InvalidArgument";
    case ErrorCode::Timeout:
      return "Timeout";
    case ErrorCode::InternalError:
      return "InternalError";
    default:
      return "Unknown";
  }
}

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
