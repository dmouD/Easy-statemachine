#include "easy_sm/core/blackboard.hpp"

#include <unordered_set>

namespace easy_sm {
namespace core {

namespace {

// 获取全局自定义序列化器互斥锁实例
std::mutex& getSerializerMutex() {
  static std::mutex serializer_mutex;
  return serializer_mutex;
}

// 获取全局自定义序列化器映射表实例
std::unordered_map<std::type_index, Blackboard::ValueToStringFn>&
getSerializerMap() {
  static std::unordered_map<std::type_index, Blackboard::ValueToStringFn>
      serializer_map;
  return serializer_map;
}

}  // 结束匿名命名空间

// 构造绑定可选父作用域的黑板实例
Blackboard::Blackboard(std::shared_ptr<Blackboard> parent)
    : parent_(std::move(parent)) {}

// 创建顶层根黑板实例
std::shared_ptr<Blackboard> Blackboard::createRoot() {
  return std::shared_ptr<Blackboard>(new Blackboard(nullptr));
}

// 基于当前黑板派生子作用域黑板
std::shared_ptr<Blackboard> Blackboard::createChildScope() {
  return std::shared_ptr<Blackboard>(new Blackboard(shared_from_this()));
}

// 写入类型擦除后的值容器并在解锁后通知匹配订阅者
void Blackboard::setErased(const std::string& key,
                           std::shared_ptr<const HolderBase> holder) {
  // 拷贝匹配的回调列表以便在解锁后触发，避免回调重入死锁
  std::vector<ChangeCallback> callbacks_to_invoke;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // 旧值交给形参持有，避免在锁内调用用户析构函数
    entries_[key].swap(holder);
    for (std::unordered_map<SubscriptionId,
                            std::pair<std::string, ChangeCallback>>::const_iterator
             it = watchers_.begin();
         it != watchers_.end(); ++it) {
      if (it->second.first == key && it->second.second) {
        callbacks_to_invoke.push_back(it->second.second);
      }
    }
  }

  // 在锁外逐个调用变更回调并隔离异常
  for (std::size_t i = 0; i < callbacks_to_invoke.size(); ++i) {
    try {
      callbacks_to_invoke[i](key);
    } catch (...) {
    }
  }
}

// 沿父链逐层加锁查找指定键对应的存储容器
std::shared_ptr<const Blackboard::HolderBase> Blackboard::findHolder(
    const std::string& key) const {
  // 任意时刻最多持有一个黑板作用域锁，彻底避免跨层加锁死锁
  const Blackboard* curr = this;
  while (curr != nullptr) {
    {
      std::lock_guard<std::mutex> lock(curr->mutex_);
      const std::unordered_map<std::string,
                               std::shared_ptr<const HolderBase>>::const_iterator
          it = curr->entries_.find(key);
      if (it != curr->entries_.end()) {
        return it->second;
      }
    }
    curr = curr->parent_.get();
  }
  return nullptr;
}

// 查询键是否存在
bool Blackboard::has(const std::string& key) const {
  return findHolder(key) != nullptr;
}

// 从当前局部作用域移除指定键
bool Blackboard::erase(const std::string& key) {
  // 早于锁声明，保证旧值在解锁后才析构
  std::shared_ptr<const HolderBase> removed;
  std::lock_guard<std::mutex> lock(mutex_);
  // 待移除的局部条目
  const auto it = entries_.find(key);
  if (it == entries_.end()) {
    return false;
  }
  removed.swap(it->second);
  entries_.erase(it);
  return true;
}

// 清空当前局部作用域中的所有键值对
void Blackboard::clearLocal() {
  // 将整个旧表移到锁外释放，允许用户析构时重新访问当前黑板
  decltype(entries_) removed;
  std::lock_guard<std::mutex> lock(mutex_);
  removed.swap(entries_);
}

// 获取所有可见键列表
std::vector<std::string> Blackboard::keys(bool include_parent) const {
  // 使用集合去重，确保被子作用域遮蔽的键仅出现一次
  std::unordered_set<std::string> seen;
  const Blackboard* curr = this;
  while (curr != nullptr) {
    {
      std::lock_guard<std::mutex> lock(curr->mutex_);
      for (std::unordered_map<std::string,
                              std::shared_ptr<const HolderBase>>::const_iterator
               it = curr->entries_.begin();
           it != curr->entries_.end(); ++it) {
        seen.insert(it->first);
      }
    }
    curr = include_parent ? curr->parent_.get() : nullptr;
  }
  return std::vector<std::string>(seen.begin(), seen.end());
}

// 订阅当前黑板上指定键的变更事件
Blackboard::SubscriptionId Blackboard::subscribe(const std::string& key,
                                                 ChangeCallback cb) {
  if (!cb) {
    return 0;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  // 分配单调递增的非零订阅句柄
  const SubscriptionId id = next_sub_id_++;
  watchers_[id] = std::make_pair(key, std::move(cb));
  return id;
}

// 取消指定标识的变更订阅
void Blackboard::unsubscribe(SubscriptionId id) {
  // 回调捕获的资源也可能在释放时访问黑板
  ChangeCallback removed;
  std::lock_guard<std::mutex> lock(mutex_);
  // 待移除的订阅条目
  const auto it = watchers_.find(id);
  if (it != watchers_.end()) {
    removed.swap(it->second.second);
    watchers_.erase(it);
  }
}

// 注册类型擦除后的全局调试字符串化器
void Blackboard::registerSerializerErased(std::type_index type_idx,
                                          ValueToStringFn fn) {
  std::lock_guard<std::mutex> lock(getSerializerMutex());
  // 由形参在解锁后释放旧序列化器及其捕获对象
  getSerializerMap()[type_idx].swap(fn);
}

// 查找指定类型已注册的调试字符串化器
Blackboard::ValueToStringFn Blackboard::lookupSerializer(
    std::type_index type_idx) {
  std::lock_guard<std::mutex> lock(getSerializerMutex());
  const std::unordered_map<std::type_index, ValueToStringFn>& map =
      getSerializerMap();
  const std::unordered_map<std::type_index, ValueToStringFn>::const_iterator
      it = map.find(type_idx);
  if (it != map.end()) {
    return it->second;
  }
  return ValueToStringFn();
}

// 导出黑板键值调试摘要映射
std::unordered_map<std::string, std::string> Blackboard::dumpSummary(
    bool include_parent) const {
  // 按从子到父的顺序快照各层容器指针，保证解锁后再调用可能耗时的字符串化逻辑
  std::vector<std::pair<std::string, std::shared_ptr<const HolderBase>>>
      snapshots;
  const Blackboard* curr = this;
  while (curr != nullptr) {
    {
      std::lock_guard<std::mutex> lock(curr->mutex_);
      for (std::unordered_map<std::string,
                              std::shared_ptr<const HolderBase>>::const_iterator
               it = curr->entries_.begin();
           it != curr->entries_.end(); ++it) {
        snapshots.push_back(*it);
      }
    }
    curr = include_parent ? curr->parent_.get() : nullptr;
  }

  // 构建结果映射，子作用域先插入且优先保留
  std::unordered_map<std::string, std::string> result;
  for (std::size_t i = 0; i < snapshots.size(); ++i) {
    if (result.find(snapshots[i].first) == result.end()) {
      result[snapshots[i].first] = snapshots[i].second->toString();
    }
  }
  return result;
}

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
