#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "easy_sm/core/blackboard.hpp"
#include "easy_sm/core/state.hpp"
#include "easy_sm/core/types.hpp"

namespace easy_sm {
namespace core {

// 前向声明状态机装配器，保持基础层与 M2 装配器解耦
class StateMachineBuilder;

// 状态实例工厂抽象接口，用于按类型动态创建状态对象
class IStateFactory {
 public:
  // 虚析构函数
  virtual ~IStateFactory() = default;

  // 根据状态标识与初始化参数黑板创建状态实例
  virtual std::shared_ptr<IState> create(const StateId& id,
                                         const Blackboard& init_params) = 0;
};

// 内部实现辅助命名空间
namespace detail {

// 编译期 SFINAE 重载优先级标签结构体
template <int PriorityLevel>
struct ConstructPriorityTag : ConstructPriorityTag<PriorityLevel - 1> {};

// 最低优先级特化标签结构体
template <>
struct ConstructPriorityTag<0> {};

// 优先匹配双参数构造 StateT(id, init_params)
template <typename StateT>
typename std::enable_if<
    std::is_constructible<StateT, const StateId&, const Blackboard&>::value,
    std::shared_ptr<IState>>::type
createStateWithPriority(const StateId& id,
                        const Blackboard& init_params,
                        ConstructPriorityTag<2>) {
  return std::make_shared<StateT>(id, init_params);
}

// 次优匹配单参数构造 StateT(id)
template <typename StateT>
typename std::enable_if<
    std::is_constructible<StateT, const StateId&>::value,
    std::shared_ptr<IState>>::type
createStateWithPriority(const StateId& id,
                        const Blackboard&,
                        ConstructPriorityTag<1>) {
  return std::make_shared<StateT>(id);
}

// 兜底匹配无参默认构造 StateT()
template <typename StateT>
typename std::enable_if<
    std::is_constructible<StateT>::value,
    std::shared_ptr<IState>>::type
createStateWithPriority(const StateId&,
                        const Blackboard&,
                        ConstructPriorityTag<0>) {
  return std::make_shared<StateT>();
}

// 针对具体状态类型的泛型工厂实现
template <typename StateT>
class TypedStateFactory : public IStateFactory {
 public:
  // 按最匹配构造函数签名实例化状态对象
  std::shared_ptr<IState> create(const StateId& id,
                                 const Blackboard& init_params) override {
    static_assert(
        std::is_constructible<StateT, const StateId&, const Blackboard&>::value ||
            std::is_constructible<StateT, const StateId&>::value ||
            std::is_constructible<StateT>::value,
        "StateT 必须提供 (const StateId&, const Blackboard&)、(const StateId&) 或 () 构造函数");
    return createStateWithPriority<StateT>(id, init_params,
                                           ConstructPriorityTag<2>());
  }
};

}  // 结束 detail 命名空间

// 线程安全的任务状态类型注册表，支持按类型名称动态实例化状态节点
class TaskRegistry {
 public:
  // 注册自定义状态工厂实例
  void registerFactory(const std::string& type_name,
                       std::shared_ptr<IStateFactory> factory);

  // 通过 C++14 SFINAE 便捷注册继承自 IState 的具体状态类型
  template <typename StateT>
  void registerStateType(const std::string& type_name);

  // 根据注册的类型名称与参数黑板实例化状态对象（未找到类型时返回空指针）
  std::shared_ptr<IState> instantiate(const std::string& type_name,
                                      const StateId& id,
                                      const Blackboard& init_params) const;

  // 查询指定类型名称是否已注册
  bool hasType(const std::string& type_name) const;

  // 注销指定类型名称的工厂
  bool unregisterFactory(const std::string& type_name);

  // 获取所有已注册类型名称列表
  std::vector<std::string> registeredTypes() const;

 private:
  // 保护工厂映射表并发读写的互斥锁
  mutable std::mutex mutex_;

  // 类型名称到工厂对象的映射表
  std::unordered_map<std::string, std::shared_ptr<IStateFactory>> factories_;
};

// 便捷注册具体状态类型
template <typename StateT>
void TaskRegistry::registerStateType(const std::string& type_name) {
  static_assert(std::is_base_of<IState, StateT>::value,
                "StateT 必须继承自 IState");
  registerFactory(type_name, std::make_shared<detail::TypedStateFactory<StateT>>());
}

// 外部配置加载器抽象接口（如后续扩展 YAML / JSON 配置装配）
class IConfigLoader {
 public:
  // 虚析构函数
  virtual ~IConfigLoader() = default;

  // 从外部配置路径加载状态与转移规则并装配到 StateMachineBuilder
  virtual ErrorCode loadInto(const std::string& source_path,
                             const TaskRegistry& registry,
                             StateMachineBuilder& builder) const = 0;
};

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
