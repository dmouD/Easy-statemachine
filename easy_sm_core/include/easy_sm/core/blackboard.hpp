#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <typeindex>
#include <typeinfo>
#include <unordered_map>
#include <utility>
#include <vector>

#include "easy_sm/core/types.hpp"

namespace easy_sm {
namespace core {

// 内部实现辅助命名空间
namespace detail {

// 编译期字符串化重载优先级标签结构体
template <
    // 重载优先级数值，数值越大匹配优先级越高
    int PriorityLevel>
struct ToStringPriorityTag : ToStringPriorityTag<PriorityLevel - 1> {};

// 最低优先级特化标签结构体
template <>
struct ToStringPriorityTag<0> {};

// 将精确布尔类型默认转换为调试字符串
template <
    // 待格式化的原始类型
    typename T>
inline typename std::enable_if<
    std::is_same<typename std::remove_cv<T>::type, bool>::value,
    std::string>::type
defaultToString(const T& value, ToStringPriorityTag<6>) {
  return value ? "true" : "false";
}

// 将标准字符串类型默认转换为调试字符串
template <
    // 待格式化的原始类型
    typename T>
inline typename std::enable_if<
    std::is_same<typename std::remove_cv<T>::type, std::string>::value,
    std::string>::type
defaultToString(const T& value, ToStringPriorityTag<5>) {
  return value;
}

// 将 C 风格字符串指针默认转换为调试字符串
template <
    // 待格式化的原始类型
    typename T>
inline typename std::enable_if<
    std::is_same<typename std::remove_cv<T>::type, const char*>::value ||
        std::is_same<typename std::remove_cv<T>::type, char*>::value,
    std::string>::type
defaultToString(const T& value, ToStringPriorityTag<4>) {
  return value != nullptr ? std::string(value) : std::string("<null>");
}

// 将空指针字面量类型默认转换为调试字符串
template <
    // 待格式化的原始类型
    typename T>
inline typename std::enable_if<
    std::is_same<typename std::remove_cv<T>::type, std::nullptr_t>::value,
    std::string>::type
defaultToString(const T&, ToStringPriorityTag<3>) {
  return std::string("<null>");
}

// 将单字节字符数值类型默认转换为整数形式字符串
template <
    // 待格式化的原始类型
    typename T>
inline typename std::enable_if<
    std::is_same<typename std::remove_cv<T>::type, char>::value ||
        std::is_same<typename std::remove_cv<T>::type, signed char>::value ||
        std::is_same<typename std::remove_cv<T>::type, unsigned char>::value,
    std::string>::type
defaultToString(const T& value, ToStringPriorityTag<2>) {
  // 用于格式化单字节整数值的字符串输出流
  std::ostringstream oss;
  oss << static_cast<int>(value);
  return oss.str();
}

// 将除布尔与单字节字符外的算术类型默认转换为调试字符串
template <
    // 待格式化的原始类型
    typename T>
inline typename std::enable_if<
    std::is_arithmetic<typename std::remove_cv<T>::type>::value &&
        !std::is_same<typename std::remove_cv<T>::type, bool>::value &&
        !std::is_same<typename std::remove_cv<T>::type, char>::value &&
        !std::is_same<typename std::remove_cv<T>::type, signed char>::value &&
        !std::is_same<typename std::remove_cv<T>::type, unsigned char>::value,
    std::string>::type
defaultToString(const T& value, ToStringPriorityTag<1>) {
  // 用于格式化算术数值的字符串输出流
  std::ostringstream oss;
  oss << value;
  return oss.str();
}

// 未匹配内建类型的兜底调试字符串化函数
template <
    // 待格式化的原始类型
    typename T>
inline std::string defaultToString(const T&, ToStringPriorityTag<0>) {
  return std::string("<") + typeid(T).name() + ">";
}

}  // 结束 detail 命名空间

// C++14 类型安全、支持父子作用域链与变更订阅的线程安全黑板
class Blackboard : public std::enable_shared_from_this<Blackboard> {
 public:
  // 订阅句柄唯一标识类型
  using SubscriptionId = std::uint64_t;

  // 键变更通知回调函数类型
  using ChangeCallback = std::function<void(const std::string& key)>;

  // 类型擦除的值字符串化函数类型
  using ValueToStringFn = std::function<std::string(const void* value_ptr)>;

  // 创建顶层根黑板实例
  static std::shared_ptr<Blackboard> createRoot();

  // 基于当前黑板派生子作用域黑板
  std::shared_ptr<Blackboard> createChildScope();

  // 向当前作用域黑板写入键值（若需显式写入根黑板请调用 setGlobal）
  template <typename T>
  void set(const std::string& key, T value);

  // 沿父链回溯至顶层根黑板并写入键值
  template <typename T>
  void setGlobal(const std::string& key, T value);

  // 无异常安全读取（优先查当前作用域，未命中则沿父链向上查找）
  template <typename T>
  bool tryGet(const std::string& key, T& out_value) const;

  // 带默认值读取（键不存在或类型不匹配时返回 default_value）
  template <
      // 目标值或默认值类型
      typename T>
  typename std::decay<const T>::type getOr(const std::string& key,
                                           const T& default_value) const;

  // 严格读取（键不存在或类型不匹配时抛出 std::runtime_error）
  template <
      // 目标值类型
      typename T>
  typename std::decay<T>::type get(const std::string& key) const;

  // 查询键是否存在（沿父作用域链查找）
  bool has(const std::string& key) const;

  // 查询键是否存在且存储类型与 T 匹配（局部遮蔽类型不匹配时不回退父作用域）
  template <typename T>
  bool hasType(const std::string& key) const;

  // 从当前局部作用域移除指定键
  bool erase(const std::string& key);

  // 清空当前局部作用域中的所有键值对
  void clearLocal();

  // 获取所有可见键列表（可选是否包含父作用域中的键）
  std::vector<std::string> keys(bool include_parent = true) const;

  // 订阅当前黑板上指定键的变更事件，返回非零订阅标识
  SubscriptionId subscribe(const std::string& key, ChangeCallback cb);

  // 取消指定标识的变更订阅
  void unsubscribe(SubscriptionId id);

  // 为自定义类型注册全局调试字符串化器
  template <typename T>
  static void registerSerializer(std::function<std::string(const T&)> fn);

  // 导出黑板键值调试摘要映射（可选是否包含父作用域）
  std::unordered_map<std::string, std::string> dumpSummary(
      bool include_parent = true) const;

 private:
  // 类型擦除值存储基类
  struct HolderBase {
    // 虚析构函数
    virtual ~HolderBase() = default;

    // 获取存储值的运行时类型索引
    virtual std::type_index type() const noexcept = 0;

    // 将存储值转换为可读字符串
    virtual std::string toString() const = 0;
  };

  // 存储具体类型值的模板容器
  template <typename T>
  struct Holder : HolderBase {
    // 构造并保存目标类型值
    explicit Holder(T v) : value(std::move(v)) {}

    // 返回存储值的类型索引
    std::type_index type() const noexcept override {
      return std::type_index(typeid(T));
    }

    // 优先使用注册的字符串化器，否则回退默认格式化
    std::string toString() const override;

    // 实际保存的数据副本
    T value;
  };

  // 私有构造函数，强制通过 createRoot 或 createChildScope 创建
  explicit Blackboard(std::shared_ptr<Blackboard> parent);

  // 写入类型擦除后的值容器并在解锁后通知匹配订阅者
  void setErased(const std::string& key,
                 std::shared_ptr<const HolderBase> holder);

  // 沿父链逐层加锁查找指定键对应的存储容器
  std::shared_ptr<const HolderBase> findHolder(const std::string& key) const;

  // 注册类型擦除后的全局调试字符串化器
  static void registerSerializerErased(std::type_index type_idx,
                                       ValueToStringFn fn);

  // 查找指定类型已注册的调试字符串化器
  static ValueToStringFn lookupSerializer(std::type_index type_idx);

  // 指向父作用域黑板的不可变共享指针
  const std::shared_ptr<Blackboard> parent_;

  // 保护当前作用域键值映射与订阅表并发访问的互斥锁
  mutable std::mutex mutex_;

  // 当前作用域的键值存储映射表
  std::unordered_map<std::string, std::shared_ptr<const HolderBase>> entries_;

  // 当前作用域注册的变更监听者映射表
  std::unordered_map<SubscriptionId, std::pair<std::string, ChangeCallback>>
      watchers_;

  // 下一个可分配的订阅标识递增计数器
  SubscriptionId next_sub_id_{1};
};

// 将存储值转换为可读字符串
template <
    // 存储在容器中的值类型
    typename T>
std::string Blackboard::Holder<T>::toString() const {
  // 先查询全局自定义序列化器
  const ValueToStringFn custom_fn =
      Blackboard::lookupSerializer(std::type_index(typeid(T)));
  if (custom_fn) {
    return custom_fn(&value);
  }
  return detail::defaultToString(value, detail::ToStringPriorityTag<6>());
}

// 向当前作用域黑板写入键值
template <typename T>
void Blackboard::set(const std::string& key, T value) {
  // 规范化存储类型以避免引用或 const 修饰差异导致类型不匹配
  using StoredType = typename std::decay<T>::type;
  std::shared_ptr<const HolderBase> holder =
      std::make_shared<const Holder<StoredType>>(std::move(value));
  setErased(key, std::move(holder));
}

// 沿父链回溯至顶层根黑板并写入键值
template <
    // 待写入的值类型
    typename T>
void Blackboard::setGlobal(const std::string& key, T value) {
  // 定位最顶层根黑板
  std::shared_ptr<Blackboard> root = shared_from_this();
  while (root->parent_ != nullptr) {
    root = root->parent_;
  }
  // 规范化存储类型，避免显式传入引用类型时与 std::move 发生绑定冲突
  using StoredType = typename std::decay<T>::type;
  root->set<StoredType>(key, std::move(value));
}

// 无异常安全读取
template <typename T>
bool Blackboard::tryGet(const std::string& key, T& out_value) const {
  // 规范化查询类型
  using StoredType = typename std::decay<T>::type;
  const std::shared_ptr<const HolderBase> holder = findHolder(key);
  if (!holder) {
    return false;
  }
  if (holder->type() != std::type_index(typeid(StoredType))) {
    return false;
  }
  const Holder<StoredType>* typed =
      static_cast<const Holder<StoredType>*>(holder.get());
  out_value = typed->value;
  return true;
}

// 带默认值读取
template <
    // 目标值或默认值类型
    typename T>
typename std::decay<const T>::type Blackboard::getOr(
    const std::string& key, const T& default_value) const {
  // 规范化返回类型并初始化回退值
  using StoredType = typename std::decay<const T>::type;
  // 读取结果或默认值副本
  StoredType out_value = default_value;
  (void)tryGet<StoredType>(key, out_value);
  return out_value;
}

// 严格读取
template <
    // 目标值类型
    typename T>
typename std::decay<T>::type Blackboard::get(const std::string& key) const {
  // 规范化查询类型并逐项校验存在性与类型一致性
  using StoredType = typename std::decay<T>::type;
  // 查找到的类型擦除容器指针
  const std::shared_ptr<const HolderBase> holder = findHolder(key);
  if (!holder) {
    throw std::runtime_error("Blackboard key not found: " + key);
  }
  if (holder->type() != std::type_index(typeid(StoredType))) {
    throw std::runtime_error("Blackboard type mismatch for key: " + key);
  }
  // 向下转型后的强类型容器指针
  const Holder<StoredType>* typed =
      static_cast<const Holder<StoredType>*>(holder.get());
  return typed->value;
}

// 查询键是否存在且存储类型与 T 匹配
template <typename T>
bool Blackboard::hasType(const std::string& key) const {
  using StoredType = typename std::decay<T>::type;
  // 按键沿父作用域链查找存储容器
  const std::shared_ptr<const HolderBase> holder = findHolder(key);
  return holder != nullptr &&
         holder->type() == std::type_index(typeid(StoredType));
}

// 为自定义类型注册全局调试字符串化器
template <typename T>
void Blackboard::registerSerializer(std::function<std::string(const T&)> fn) {
  if (!fn) {
    return;
  }
  using StoredType = typename std::decay<T>::type;
  // 将强类型回调包装为类型擦除的 void* 访问器
  ValueToStringFn erased_fn = [fn](const void* value_ptr) -> std::string {
    const StoredType* typed_ptr = static_cast<const StoredType*>(value_ptr);
    return fn(*typed_ptr);
  };
  registerSerializerErased(std::type_index(typeid(StoredType)),
                           std::move(erased_fn));
}

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
