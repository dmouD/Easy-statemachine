#pragma once

#include <string>
#include <utility>
#include <vector>

#include "easy_sm/core/types.hpp"

namespace easy_sm {
namespace core {

// 图导出器使用的状态节点快照描述结构体
struct GraphStateInfo {
  // 状态唯一标识
  StateId id;

  // 父状态唯一标识（顶层状态默认为 root）
  StateId parent{builtin::kRootStateId};

  // 是否为包含子状态的复合状态
  bool is_composite{false};

  // 复合状态的默认初始子状态标识
  StateId initial_child;

  // 复合状态的历史恢复模式
  HistoryMode history_mode{HistoryMode::None};

  // 该状态当前是否处于活跃状态路径中
  bool is_active{false};

  // 默认构造函数
  GraphStateInfo() = default;

  // 参数化构造函数，兼容 C++14 花括号初始化
  GraphStateInfo(StateId state_id,
                 StateId parent_id = builtin::kRootStateId,
                 bool composite = false,  // 是否为复合状态
                 StateId init_child = "",  // 默认初始子状态标识
                 HistoryMode hist_mode = HistoryMode::None,  // 历史恢复策略
                 bool active = false)  // 当前是否处于活跃路径
      : id(std::move(state_id)),
        parent(std::move(parent_id)),
        is_composite(composite),
        initial_child(std::move(init_child)),
        history_mode(hist_mode),
        is_active(active) {}
};

// 图导出器使用的状态转移边快照描述结构体
struct GraphTransitionInfo {
  // 源状态唯一标识（通配符 "*" 表示全局抢占转移）
  StateId from;

  // 触发转移的事件标识
  EventId event;

  // 目标状态唯一标识（内部转移时可为空）
  StateId to;

  // 转移语义类型
  TransitionKind kind{TransitionKind::External};

  // 可选转移规则描述文本
  std::string description;

  // 默认构造函数
  GraphTransitionInfo() = default;

  // 参数化构造函数，兼容 C++14 花括号初始化
  GraphTransitionInfo(StateId from_state,
                      EventId event_id,
                      StateId to_state,
                      TransitionKind transition_kind = TransitionKind::External,  // 转移语义类型
                      std::string desc = "")  // 转移规则描述文本
      : from(std::move(from_state)),
        event(std::move(event_id)),
        to(std::move(to_state)),
        kind(transition_kind),
        description(std::move(desc)) {}
};

// 状态机拓扑与当前活跃状态完整快照结构体
struct GraphSnapshot {
  // 状态机实例名称
  std::string machine_name{"easy_sm"};

  // 顶层初始状态唯一标识
  StateId initial_state;

  // 全部状态节点快照列表
  std::vector<GraphStateInfo> states;

  // 全部转移规则快照列表
  std::vector<GraphTransitionInfo> transitions;

  // 当前活跃状态路径列表
  std::vector<StateId> active_path;

  // 默认构造函数
  GraphSnapshot() = default;
};

// 状态机可视化图导出器抽象接口
class IGraphExporter {
 public:
  // 虚析构函数
  virtual ~IGraphExporter() = default;

  // 将状态机快照导出为目标格式文本（例如 Mermaid 或 Graphviz DOT）
  virtual std::string exportGraph(const GraphSnapshot& snapshot) const = 0;
};

// Mermaid stateDiagram-v2 格式状态图导出器
class MermaidExporter : public IGraphExporter {
 public:
  // Mermaid 导出配置选项结构体
  struct MermaidOptions {
    // 是否显示复合状态历史模式标注（[H] / [H*]）
    bool show_history_notes{true};

    // 是否高亮当前处于活跃状态的节点
    bool highlight_active{true};

    // 默认构造函数
    MermaidOptions() = default;
  };

  // 默认构造函数
  MermaidExporter();

  // 使用导出选项构造 Mermaid 导出器
  explicit MermaidExporter(MermaidOptions options);

  // 将状态机快照渲染为 Mermaid stateDiagram-v2 文本
  std::string exportGraph(const GraphSnapshot& snapshot) const override;

 private:
  // Mermaid 渲染选项配置
  MermaidOptions options_;
};

// Graphviz DOT 格式状态图导出器
class DotExporter : public IGraphExporter {
 public:
  // Graphviz DOT 导出配置选项结构体
  struct DotOptions {
    // 有向图布局方向（例如 TB 或 LR）
    std::string rankdir{"TB"};

    // 是否高亮当前处于活跃状态的节点
    bool highlight_active{true};

    // 默认构造函数
    DotOptions() = default;
  };

  // 默认构造函数
  DotExporter();

  // 使用导出选项构造 DOT 导出器
  explicit DotExporter(DotOptions options);

  // 将状态机快照渲染为 Graphviz DOT 有向图文本
  std::string exportGraph(const GraphSnapshot& snapshot) const override;

 private:
  // DOT 渲染选项配置
  DotOptions options_;
};

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
