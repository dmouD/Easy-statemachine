#pragma once

#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "example_interfaces/action/fibonacci.hpp"
#include "example_interfaces/srv/set_bool.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

namespace easy_sm_ros_test {

// 生成包含进程号与递增计数器的唯一 ROS 命名标识，防止重复测试冲突
inline std::string uniqueName(const std::string& prefix) {
  // 全局单调递增序号原子计数器
  static std::atomic<std::uint64_t> seq_counter{1};
  // 当前进程号
  const pid_t pid = ::getpid();
  // 本次分配的唯一序号
  const std::uint64_t seq = seq_counter.fetch_add(1);
  return prefix + "_" + std::to_string(pid) + "_" + std::to_string(seq);
}

// 在限定墙钟超时内轮询等待谓词条件满足，可选执行步进回调
template <
    // 布尔谓词可调用对象类型
    typename PredicateFn,
    // 每轮等待执行的步进可调用对象类型
    typename StepFn>
inline bool waitForCondition(
    PredicateFn pred,
    std::chrono::milliseconds timeout_ms,
    StepFn step_fn,
    std::chrono::milliseconds poll_interval = std::chrono::milliseconds(10)) {
  // 计算等待截止时间点
  const std::chrono::steady_clock::time_point deadline =
      std::chrono::steady_clock::now() + timeout_ms;
  while (std::chrono::steady_clock::now() < deadline) {
    if (pred()) {
      return true;
    }
    step_fn();
    std::this_thread::sleep_for(poll_interval);
  }
  return pred();
}

// 简化版条件轮询辅助函数（无额外步进回调）
template <
    // 布尔谓词可调用对象类型
    typename PredicateFn>
inline bool waitForCondition(
    PredicateFn pred,
    std::chrono::milliseconds timeout_ms = std::chrono::milliseconds(3000),
    std::chrono::milliseconds poll_interval = std::chrono::milliseconds(10)) {
  return waitForCondition(pred, timeout_ms, []() {}, poll_interval);
}

// 向 /clock 话题发布指定秒与纳秒的仿真时间消息
inline void publishSimClock(
    const rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr& pub,
    std::int32_t sec,
    std::uint32_t nanosec) {
  // 待发布的时钟消息对象
  rosgraph_msgs::msg::Clock msg;
  msg.clock.sec = sec;
  msg.clock.nanosec = nanosec;
  pub->publish(msg);
}

// 全局 ROS 2 测试环境守护类，负责隔离默认域 ID 并初始化及关闭 rclcpp
class RosGlobalEnv : public ::testing::Environment {
 public:
  // 在全部测试开始前设置本地回环发现与默认域 ID 并初始化 rclcpp
  void SetUp() override {
    // 使用 overwrite=0 保留外部显式传入的 ROS_DOMAIN_ID（例如 77）
    ::setenv("ROS_DOMAIN_ID", "83", 0);
    ::setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 0);
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  // 在全部测试结束后安全关闭 rclcpp 上下文
  void TearDown() override {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

// 多线程执行器 RAII 守护类，后台运行 spin() 并在析构时安全取消与汇合线程
class MultiThreadExecGuard {
 public:
  // 默认构造函数
  MultiThreadExecGuard() = default;

  // 禁用拷贝构造函数
  MultiThreadExecGuard(const MultiThreadExecGuard&) = delete;

  // 禁用拷贝赋值运算符
  MultiThreadExecGuard& operator=(const MultiThreadExecGuard&) = delete;

  // 析构函数，自动停止并汇合后台执行线程
  ~MultiThreadExecGuard() { stop(); }

  // 向执行器添加普通节点接口
  void addNode(const rclcpp::Node::SharedPtr& node) { exec_.add_node(node); }

  // 向执行器添加节点基础接口（兼容 LifecycleNode）
  void addNode(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr&
                   node_base) {
    exec_.add_node(node_base);
  }

  // 启动后台线程运行 MultiThreadedExecutor::spin() 并等待进入自旋状态
  void start() {
    if (started_.exchange(true)) {
      return;
    }
    spin_thread_ = std::thread([this]() { exec_.spin(); });
    // 等待执行器进入自旋状态的截止时间
    const std::chrono::steady_clock::time_point deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
    while (!exec_.is_spinning() &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }

  // 取消执行器运行并汇合后台线程，防止悬挂线程泄漏
  void stop() {
    if (!started_.exchange(false)) {
      return;
    }
    exec_.cancel();
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
  }

 private:
  // ROS 2 多线程执行器实例
  rclcpp::executors::MultiThreadedExecutor exec_;

  // 标记执行器后台线程是否已启动
  std::atomic<bool> started_{false};

  // 运行执行器 spin() 的工作线程对象
  std::thread spin_thread_;
};

// 可控可汇合的本地 Fibonacci Action 测试桩服务端（无分离线程）
class StubFibonacciServer {
 public:
  // Fibonacci 动作类型别名
  using Fibonacci = example_interfaces::action::Fibonacci;

  // 服务端目标句柄类型别名
  using GoalHandle = rclcpp_action::ServerGoalHandle<Fibonacci>;

  // 在指定节点上创建 Fibonacci 测试动作服务端
  StubFibonacciServer(const rclcpp::Node::SharedPtr& node,
                      const std::string& action_name) {
    server_ = rclcpp_action::create_server<Fibonacci>(
        node, action_name,
        [this](const rclcpp_action::GoalUUID&,
               std::shared_ptr<const Fibonacci::Goal>) {
          received_goals.fetch_add(1);
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<GoalHandle>) {
          received_cancels.fetch_add(1);
          if (ignore_cancel.load()) {
            return rclcpp_action::CancelResponse::REJECT;
          }
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandle> gh) {
          std::lock_guard<std::mutex> lock(workers_mutex_);
          if (stop_requested_.load()) {
            return;
          }
          workers_.emplace_back([this, gh]() { executeGoal(gh); });
        });
  }

  // 析构函数，通知工作线程退出并等待全部线程安全汇合
  ~StubFibonacciServer() {
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      stop_requested_.store(true);
      released_ = true;
    }
    gate_cv_.notify_all();

    // 移出工作线程集合在锁外汇合，避免潜在死锁
    std::vector<std::thread> to_join;
    {
      std::lock_guard<std::mutex> lock(workers_mutex_);
      to_join = std::move(workers_);
      workers_.clear();
    }
    for (auto& t : to_join) {
      if (t.joinable()) {
        t.join();
      }
    }
  }

  // 手动放行处于 hold_until_released 模式的目标执行线程
  void release() {
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      released_ = true;
    }
    gate_cv_.notify_all();
  }

  // 复位手动放行门控，便于重复测试调用
  void resetReleaseGate() {
    std::lock_guard<std::mutex> lock(gate_mutex_);
    released_ = false;
  }

  // 已受理的目标总计数
  std::atomic<int> received_goals{0};

  // 已收到的取消请求总计数
  std::atomic<int> received_cancels{0};

  // 是否强制中止所有目标
  std::atomic<bool> abort_goals{false};

  // 是否拒绝客户端发起的取消请求
  std::atomic<bool> ignore_cancel{false};

  // 是否阻塞等待 release() 后再继续发送反馈与成功结果
  std::atomic<bool> hold_until_released{false};

  // 每步反馈之间的执行延迟（毫秒）
  std::atomic<int> step_delay_ms{35};

 private:
  // 在工作线程中执行单个 Fibonacci 目标生命周期
  void executeGoal(const std::shared_ptr<GoalHandle>& gh) {
    // 构造动作结果与反馈消息
    auto result = std::make_shared<Fibonacci::Result>();
    auto feedback = std::make_shared<Fibonacci::Feedback>();

    if (hold_until_released.load()) {
      std::unique_lock<std::mutex> lock(gate_mutex_);
      gate_cv_.wait(lock, [this]() {
        return released_ || stop_requested_.load();
      });
      if (stop_requested_.load()) {
        return;
      }
      // 放行后先发布一条延迟反馈再返回成功结果
      feedback->sequence = {0, 1, 1};
      if (rclcpp::ok()) {
        gh->publish_feedback(feedback);
      }
      result->sequence = {0, 1, 1, 2};
      if (rclcpp::ok()) {
        gh->succeed(result);
      }
      return;
    }

    // 短暂等待确保同一进程内 Action 反馈话题匹配就绪
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    // 模拟 3 步渐进执行与取消检测
    feedback->sequence = {0, 1};
    for (int step = 0; step < 3; ++step) {
      if (stop_requested_.load() || !rclcpp::ok()) {
        return;
      }
      if (!ignore_cancel.load() && gh->is_canceling()) {
        gh->canceled(result);
        return;
      }
      if (abort_goals.load()) {
        gh->abort(result);
        return;
      }
      feedback->sequence.push_back(step + 1);
      gh->publish_feedback(feedback);
      std::this_thread::sleep_for(
          std::chrono::milliseconds(step_delay_ms.load()));
    }

    if (!ignore_cancel.load() && gh->is_canceling()) {
      gh->canceled(result);
      return;
    }
    if (abort_goals.load()) {
      gh->abort(result);
      return;
    }
    result->sequence = feedback->sequence;
    gh->succeed(result);
  }

  // ROS 2 Fibonacci 动作服务端指针
  rclcpp_action::Server<Fibonacci>::SharedPtr server_;

  // 保护工作线程集合的互斥锁
  std::mutex workers_mutex_;

  // 活跃工作线程列表
  std::vector<std::thread> workers_;

  // 保护放行门控的条件变量互斥锁
  std::mutex gate_mutex_;

  // 用于确定性放行延迟反馈和结果的同步条件变量
  std::condition_variable gate_cv_;

  // 手动放行标志位
  bool released_{false};

  // 服务端停止销毁标志位
  std::atomic<bool> stop_requested_{false};
};

// 可控可汇合的本地 SetBool Service 测试桩服务端（基于延迟响应，永不阻塞 spin_some 线程）
class StubSetBoolServer {
 public:
  // SetBool 服务类型别名
  using SetBool = example_interfaces::srv::SetBool;

  // 在指定节点上创建非阻塞延迟响应的 SetBool 测试服务端
  StubSetBoolServer(const rclcpp::Node::SharedPtr& node,
                    const std::string& service_name) {
    server_ = node->create_service<SetBool>(
        service_name,
        [this](std::shared_ptr<rclcpp::Service<SetBool>> service,
               std::shared_ptr<rmw_request_id_t> req_header,
               std::shared_ptr<SetBool::Request> req) {
          request_count.fetch_add(1);
          std::lock_guard<std::mutex> lock(workers_mutex_);
          if (stop_requested_.load()) {
            return;
          }
          workers_.emplace_back([this, service, req_header, req]() {
            if (hold_until_released.load()) {
              std::unique_lock<std::mutex> g_lock(gate_mutex_);
              gate_cv_.wait(g_lock, [this]() {
                return released_ || stop_requested_.load();
              });
            } else if (response_delay_ms.load() > 0) {
              std::unique_lock<std::mutex> g_lock(gate_mutex_);
              gate_cv_.wait_for(
                  g_lock, std::chrono::milliseconds(response_delay_ms.load()),
                  [this]() { return stop_requested_.load(); });
            }
            if (stop_requested_.load() || !rclcpp::ok()) {
              return;
            }
            // 构造并发送服务响应
            SetBool::Response resp;
            resp.success = req->data;
            resp.message = req->data ? "ok" : "false";
            service->send_response(*req_header, resp);
          });
        });
  }

  // 析构函数，唤醒工作线程并安全汇合全部工作线程
  ~StubSetBoolServer() {
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      stop_requested_.store(true);
      released_ = true;
    }
    gate_cv_.notify_all();

    // 移出工作线程集合在锁外汇合
    std::vector<std::thread> to_join;
    {
      std::lock_guard<std::mutex> lock(workers_mutex_);
      to_join = std::move(workers_);
      workers_.clear();
    }
    for (auto& t : to_join) {
      if (t.joinable()) {
        t.join();
      }
    }
  }

  // 手动放行处于 hold_until_released 模式的服务请求
  void release() {
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      released_ = true;
    }
    gate_cv_.notify_all();
  }

  // 复位放行门控标志位
  void resetReleaseGate() {
    std::lock_guard<std::mutex> lock(gate_mutex_);
    released_ = false;
  }

  // 已收到的服务请求次数计数
  std::atomic<int> request_count{0};

  // 是否阻塞等待 release() 再返回响应
  std::atomic<bool> hold_until_released{false};

  // 响应固定延迟毫秒数
  std::atomic<int> response_delay_ms{0};

 private:
  // ROS 2 SetBool 服务端指针
  rclcpp::Service<SetBool>::SharedPtr server_;

  // 保护工作线程集合的互斥锁
  std::mutex workers_mutex_;

  // 处理异步响应的工作线程集合
  std::vector<std::thread> workers_;

  // 保护门控状态的条件变量互斥锁
  std::mutex gate_mutex_;

  // 控制确定性延迟回复释放的条件变量
  std::condition_variable gate_cv_;

  // 手动放行标志位
  bool released_{false};

  // 服务端销毁标志位
  std::atomic<bool> stop_requested_{false};
};

}  // 结束 easy_sm_ros_test 命名空间
