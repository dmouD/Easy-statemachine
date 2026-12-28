#include "easy_sm/core/task_registry.hpp"

#include <utility>

namespace easy_sm {
namespace core {

// 注册自定义状态工厂实例
void TaskRegistry::registerFactory(const std::string& type_name,
                                   std::shared_ptr<IStateFactory> factory) {
  if (type_name.empty() || !factory) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  // 旧工厂交给形参持有，在解锁后析构
  factories_[type_name].swap(factory);
}

// 根据注册的类型名称与参数黑板实例化状态对象
std::shared_ptr<IState> TaskRegistry::instantiate(
    const std::string& type_name,
    const StateId& id,
    const Blackboard& init_params) const {
  // 在锁内提取工厂共享指针，释放锁后再调用工厂创建逻辑以避免锁顺序死锁
  std::shared_ptr<IStateFactory> factory;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::unordered_map<std::string, std::shared_ptr<IStateFactory>>::
        const_iterator it = factories_.find(type_name);
    if (it == factories_.end()) {
      return nullptr;
    }
    factory = it->second;
  }
  return factory ? factory->create(id, init_params) : nullptr;
}

// 查询指定类型名称是否已注册
bool TaskRegistry::hasType(const std::string& type_name) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return factories_.find(type_name) != factories_.end();
}

// 注销指定类型名称的工厂
bool TaskRegistry::unregisterFactory(const std::string& type_name) {
  // 允许旧工厂在析构时重入注册表
  std::shared_ptr<IStateFactory> removed;
  std::lock_guard<std::mutex> lock(mutex_);
  // 待注销的工厂条目
  const auto it = factories_.find(type_name);
  if (it == factories_.end()) {
    return false;
  }
  removed.swap(it->second);
  factories_.erase(it);
  return true;
}

// 获取所有已注册类型名称列表
std::vector<std::string> TaskRegistry::registeredTypes() const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> types;
  types.reserve(factories_.size());
  for (std::unordered_map<std::string, std::shared_ptr<IStateFactory>>::
           const_iterator it = factories_.begin();
       it != factories_.end(); ++it) {
    types.push_back(it->first);
  }
  return types;
}

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
