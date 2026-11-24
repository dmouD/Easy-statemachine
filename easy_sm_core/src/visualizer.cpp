#include "easy_sm/core/visualizer.hpp"

#include <cctype>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

namespace easy_sm {
namespace core {

namespace {

// 将原始状态标识清洗为合法标识符前缀（仅保留字母、数字与下划线）
std::string sanitizeIdentifier(const std::string& raw) {
  std::string out;
  out.reserve(raw.size());
  for (std::size_t i = 0; i < raw.size(); ++i) {
    const unsigned char ch = static_cast<unsigned char>(raw[i]);
    if (std::isalnum(ch) || ch == '_') {
      out.push_back(static_cast<char>(ch));
    } else {
      out.push_back('_');
    }
  }
  if (out.empty()) {
    out = "state";
  } else if (std::isdigit(static_cast<unsigned char>(out[0]))) {
    out = "s_" + out;
  }
  return out;
}

// 转义标签字符串中的反斜杠、双引号与换行符以便安全嵌入图文本
std::string escapeLabel(
    // 待转义的原始标签文本
    const std::string& input) {
  // 转义后的输出字符串
  std::string out;
  out.reserve(input.size());
  for (std::size_t i = 0; i < input.size(); ++i) {
    // 当前扫描字符
    const char ch = input[i];
    if (ch == '\\' || ch == '"') {
      out.push_back('\\');
      out.push_back(ch);
    } else if (ch == '\r') {
      // 统一将 CRLF 与单独 CR 规整为转义换行符，避免残留裸回车符
      if (i + 1 < input.size() && input[i + 1] == '\n') {
        ++i;
      }
      out.append("\\n");
    } else if (ch == '\n') {
      out.append("\\n");
    } else {
      out.push_back(ch);
    }
  }
  return out;
}

// 构建全局活跃状态集合，同时兼容 active_path 与节点自身 is_active 标志
std::unordered_set<StateId> collectActiveStates(const GraphSnapshot& snapshot) {
  std::unordered_set<StateId> active;
  for (std::size_t i = 0; i < snapshot.active_path.size(); ++i) {
    if (!snapshot.active_path[i].empty() &&
        snapshot.active_path[i] != builtin::kRootStateId) {
      active.insert(snapshot.active_path[i]);
    }
  }
  for (std::size_t i = 0; i < snapshot.states.size(); ++i) {
    if (snapshot.states[i].is_active && !snapshot.states[i].id.empty() &&
        snapshot.states[i].id != builtin::kRootStateId) {
      active.insert(snapshot.states[i].id);
    }
  }
  return active;
}

// 构造转移边展示标签文本
std::string buildTransitionLabel(const GraphTransitionInfo& tr) {
  std::string label = tr.event;
  if (tr.kind == TransitionKind::Internal) {
    label += " [internal]";
  } else if (tr.kind == TransitionKind::Local) {
    label += " [local]";
  }
  if (!tr.description.empty()) {
    label += " (" + tr.description + ")";
  }
  return label;
}

// 清洗 Mermaid 单行转移标签中的换行与回车符，防止破坏 stateDiagram-v2 语法
std::string sanitizeMermaidTransitionLabel(
    // 待清洗的单行转移标签原文
    const std::string& input) {
  // 清洗后的单行标签输出字符串
  std::string out;
  out.reserve(input.size());
  for (std::size_t i = 0; i < input.size(); ++i) {
    // 当前扫描字符
    const char ch = input[i];
    if (ch == '\r') {
      if (i + 1 < input.size() && input[i + 1] == '\n') {
        ++i;
      }
      out.push_back(' ');
    } else if (ch == '\n') {
      out.push_back(' ');
    } else {
      out.push_back(ch);
    }
  }
  return out;
}

// 递归渲染 Mermaid 状态节点与复合子状态块
void renderMermaidNode(
    std::ostringstream& oss,
    const std::string& indent,
    const GraphStateInfo& node,
    const std::unordered_map<StateId, std::vector<const GraphStateInfo*>>&
        children_map,
    const std::unordered_map<StateId, std::string>& alias_map,
    bool show_history_notes,
    std::unordered_set<StateId>& visited) {
  if (visited.find(node.id) != visited.end()) {
    return;
  }
  visited.insert(node.id);

  const std::unordered_map<StateId, std::string>::const_iterator alias_it =
      alias_map.find(node.id);
  // 当前节点在 Mermaid 中的安全别名
  const std::string alias =
      (alias_it != alias_map.end()) ? alias_it->second : sanitizeIdentifier(node.id);

  // 构建显示标签并按配置附加历史恢复标记
  std::string display_label = escapeLabel(node.id);
  if (show_history_notes && node.is_composite) {
    if (node.history_mode == HistoryMode::Shallow) {
      display_label += " [H]";
    } else if (node.history_mode == HistoryMode::Deep) {
      display_label += " [H*]";
    }
  }

  const std::unordered_map<StateId, std::vector<const GraphStateInfo*>>::
      const_iterator child_it = children_map.find(node.id);
  // 当前节点是否存在子状态
  const bool has_children =
      (child_it != children_map.end() && !child_it->second.empty());

  if (node.is_composite || has_children) {
    oss << indent << "state \"" << display_label << "\" as " << alias << " {\n";
    if (!node.initial_child.empty()) {
      const std::unordered_map<StateId, std::string>::const_iterator init_it =
          alias_map.find(node.initial_child);
      if (init_it != alias_map.end()) {
        oss << indent << "  [*] --> " << init_it->second << '\n';
      }
    }
    if (has_children) {
      for (std::size_t i = 0; i < child_it->second.size(); ++i) {
        renderMermaidNode(oss, indent + "  ", *child_it->second[i],
                          children_map, alias_map, show_history_notes, visited);
      }
    }
    oss << indent << "}\n";
  } else {
    oss << indent << "state \"" << display_label << "\" as " << alias << '\n';
  }
}

// 判断候选状态是否位于指定复合状态自身或其子树内部，避免 Graphviz lhead/ltail 越界告警
bool isDotInSubtree(
    // 待检查的候选状态标识
    const StateId& candidate,
    // 目标祖先复合状态标识
    const StateId& ancestor,
    // 状态父子关系映射表
    const std::unordered_map<StateId, StateId>& parent_map) {
  // 当前向上回溯的状态标识
  StateId curr = candidate;
  // 已访问状态集合，用于防止异常环状父子关系死循环
  std::unordered_set<StateId> seen;
  while (!curr.empty()) {
    if (curr == ancestor) {
      return true;
    }
    if (seen.find(curr) != seen.end()) {
      break;
    }
    seen.insert(curr);
    // 父节点查找迭代器
    const std::unordered_map<StateId, StateId>::const_iterator it =
        parent_map.find(curr);
    if (it == parent_map.end()) {
      break;
    }
    curr = it->second;
  }
  return false;
}

// 将状态标识解析为 DOT 实际连接节点名（复合状态映射到簇内隐形锚点）
std::string resolveDotEndpoint(
    // 待解析的状态标识
    const StateId& state_id,
    // 全部复合状态标识集合
    const std::unordered_set<StateId>& composite_ids,
    // 复合状态到簇内隐形锚点名称的映射表
    const std::unordered_map<StateId, std::string>& anchor_map) {
  if (composite_ids.find(state_id) != composite_ids.end()) {
    // 锚点映射查找迭代器
    const std::unordered_map<StateId, std::string>::const_iterator it =
        anchor_map.find(state_id);
    if (it != anchor_map.end()) {
      return it->second;
    }
  }
  return state_id;
}

// 递归渲染 Graphviz DOT 状态节点与复合子图簇
void renderDotNode(
    // DOT 文本输出流
    std::ostringstream& oss,
    // 当前层级缩进前缀
    const std::string& indent,
    // 当前待渲染状态节点描述
    const GraphStateInfo& node,
    // 父节点到子节点列表的映射表
    const std::unordered_map<StateId, std::vector<const GraphStateInfo*>>&
        children_map,
    // 状态标识到合法别名的映射表
    const std::unordered_map<StateId, std::string>& alias_map,
    // 状态父子关系映射表
    const std::unordered_map<StateId, StateId>& parent_map,
    // 全部复合状态标识集合
    const std::unordered_set<StateId>& composite_ids,
    // 复合状态到簇内隐形锚点名称的映射表
    const std::unordered_map<StateId, std::string>& anchor_map,
    // 复合状态到簇内初始入口点名称的映射表
    const std::unordered_map<StateId, std::string>& start_node_map,
    // 当前处于活跃状态路径上的状态集合
    const std::unordered_set<StateId>& active_states,
    // 是否高亮活跃状态标志
    bool highlight_active,
    // 已渲染状态集合，防止重复渲染
    std::unordered_set<StateId>& visited) {
  if (visited.find(node.id) != visited.end()) {
    return;
  }
  visited.insert(node.id);

  const std::unordered_map<StateId, std::string>::const_iterator alias_it =
      alias_map.find(node.id);
  // 当前节点在 DOT 中的安全别名
  const std::string alias =
      (alias_it != alias_map.end()) ? alias_it->second : sanitizeIdentifier(node.id);
  // 当前节点是否处于活跃状态且启用了高亮
  const bool is_active =
      highlight_active && (active_states.find(node.id) != active_states.end());

  const std::unordered_map<StateId, std::vector<const GraphStateInfo*>>::
      const_iterator child_it = children_map.find(node.id);
  // 当前节点是否存在子状态
  const bool has_children =
      (child_it != children_map.end() && !child_it->second.empty());

  if (composite_ids.find(node.id) != composite_ids.end() || has_children) {
    // 复合状态子图簇显示标签
    std::string cluster_label = escapeLabel(node.id);
    if (node.history_mode == HistoryMode::Shallow) {
      cluster_label += " [Shallow]";
    } else if (node.history_mode == HistoryMode::Deep) {
      cluster_label += " [Deep]";
    }
    oss << indent << "subgraph \"cluster_" << alias << "\" {\n";
    oss << indent << "  label=\"" << cluster_label << "\";\n";
    if (is_active) {
      oss << indent << "  color=\"#28a745\";\n";
      oss << indent << "  style=\"rounded,bold\";\n";
    } else {
      oss << indent << "  style=\"rounded,dashed\";\n";
    }

    // 在簇内生成隐形锚点，确保空复合状态与跨簇边均可安全附着到当前子图边界
    const std::unordered_map<StateId, std::string>::const_iterator anchor_it =
        anchor_map.find(node.id);
    if (anchor_it != anchor_map.end()) {
      oss << indent << "  \"" << escapeLabel(anchor_it->second)
          << "\" [shape=point, style=invis, width=0, height=0, label=\"\"];\n";
    }

    if (!node.initial_child.empty()) {
      // 簇内初始圆点名称查找迭代器
      const std::unordered_map<StateId, std::string>::const_iterator start_it =
          start_node_map.find(node.id);
      // 簇内初始圆点节点名
      const std::string start_node =
          (start_it != start_node_map.end()) ? start_it->second
                                             : ("__start_" + alias);
      // 初始子状态的实际连接目标节点名
      const std::string target_node =
          resolveDotEndpoint(node.initial_child, composite_ids, anchor_map);
      oss << indent << "  \"" << escapeLabel(start_node)
          << "\" [shape=point, width=0.15, label=\"\"];\n";
      oss << indent << "  \"" << escapeLabel(start_node) << "\" -> \""
          << escapeLabel(target_node) << "\"";
      if (composite_ids.find(node.initial_child) != composite_ids.end() &&
          !isDotInSubtree(node.id, node.initial_child, parent_map)) {
        // 初始子复合状态的别名查找迭代器
        const std::unordered_map<StateId, std::string>::const_iterator
            init_alias_it = alias_map.find(node.initial_child);
        if (init_alias_it != alias_map.end()) {
          oss << " [lhead=\"cluster_" << init_alias_it->second << "\"]";
        }
      }
      oss << ";\n";
    }
    if (has_children) {
      for (std::size_t i = 0; i < child_it->second.size(); ++i) {
        renderDotNode(oss, indent + "  ", *child_it->second[i], children_map,
                      alias_map, parent_map, composite_ids, anchor_map,
                      start_node_map, active_states, highlight_active, visited);
      }
    }
    oss << indent << "}\n";
  } else {
    oss << indent << "\"" << escapeLabel(node.id) << "\" [label=\""
        << escapeLabel(node.id) << "\", shape=box";
    if (is_active) {
      oss << ", color=\"#28a745\", style=\"rounded,bold\"";
    } else {
      oss << ", style=\"rounded\"";
    }
    oss << "];\n";
  }
}

}  // 结束匿名命名空间

// 默认构造函数
MermaidExporter::MermaidExporter() : options_() {}

// 使用导出选项构造 Mermaid 导出器
MermaidExporter::MermaidExporter(MermaidOptions options)
    : options_(std::move(options)) {}

// 将状态机快照渲染为 Mermaid stateDiagram-v2 文本
std::string MermaidExporter::exportGraph(const GraphSnapshot& snapshot) const {
  std::ostringstream oss;
  oss << "stateDiagram-v2\n";

  // 为所有注册状态分配无冲突的合法 Mermaid 别名
  std::unordered_map<StateId, std::string> alias_map;
  std::unordered_set<std::string> used_aliases;
  used_aliases.insert("__global__");

  std::unordered_set<StateId> registered_ids;
  for (std::size_t i = 0; i < snapshot.states.size(); ++i) {
    registered_ids.insert(snapshot.states[i].id);
  }

  for (std::size_t i = 0; i < snapshot.states.size(); ++i) {
    const StateId& state_id = snapshot.states[i].id;
    if (alias_map.find(state_id) != alias_map.end()) {
      continue;
    }
    // 清洗后的基础 Mermaid 别名
    const std::string base = sanitizeIdentifier(state_id);
    // 去重后的候选别名
    std::string candidate = base;
    // 别名冲突自增后缀
    std::size_t suffix = 1;
    while (used_aliases.find(candidate) != used_aliases.end()) {
      candidate = base + "_" + std::to_string(suffix++);
    }
    used_aliases.insert(candidate);
    alias_map[state_id] = candidate;
  }

  // 构建父节点到子节点列表的映射（父节点未注册时提升到顶层以便完整展示）
  std::unordered_map<StateId, std::vector<const GraphStateInfo*>> children_map;
  std::vector<const GraphStateInfo*> root_nodes;
  for (std::size_t i = 0; i < snapshot.states.size(); ++i) {
    const GraphStateInfo& info = snapshot.states[i];
    if (info.parent.empty() || info.parent == builtin::kRootStateId ||
        registered_ids.find(info.parent) == registered_ids.end()) {
      root_nodes.push_back(&info);
    } else {
      children_map[info.parent].push_back(&info);
    }
  }

  // 输出顶层初始状态入口连线
  if (!snapshot.initial_state.empty()) {
    const std::unordered_map<StateId, std::string>::const_iterator init_it =
        alias_map.find(snapshot.initial_state);
    if (init_it != alias_map.end()) {
      oss << "  [*] --> " << init_it->second << '\n';
    }
  }

  // 递归输出所有顶层与嵌套状态节点
  std::unordered_set<StateId> visited;
  for (std::size_t i = 0; i < root_nodes.size(); ++i) {
    renderMermaidNode(oss, "  ", *root_nodes[i], children_map, alias_map,
                      options_.show_history_notes, visited);
  }

  // 若存在全局通配抢占转移规则，声明全局虚拟源节点
  bool has_global_rule = false;
  for (std::size_t i = 0; i < snapshot.transitions.size(); ++i) {
    if (snapshot.transitions[i].from == "*") {
      has_global_rule = true;
      break;
    }
  }
  if (has_global_rule) {
    oss << "  state \"GLOBAL (*)\" as __global__\n";
  }

  // 输出全部状态转移边
  for (std::size_t i = 0; i < snapshot.transitions.size(); ++i) {
    const GraphTransitionInfo& tr = snapshot.transitions[i];
    // 转移起点状态别名
    std::string from_alias;
    if (tr.from == "*") {
      from_alias = "__global__";
    } else {
      const std::unordered_map<StateId, std::string>::const_iterator it =
          alias_map.find(tr.from);
      from_alias =
          (it != alias_map.end()) ? it->second : sanitizeIdentifier(tr.from);
    }

    // 转移终点状态别名
    std::string to_alias;
    if (tr.kind == TransitionKind::Internal || tr.to.empty()) {
      to_alias = from_alias;
    } else {
      const std::unordered_map<StateId, std::string>::const_iterator it =
          alias_map.find(tr.to);
      to_alias =
          (it != alias_map.end()) ? it->second : sanitizeIdentifier(tr.to);
    }

    oss << "  " << from_alias << " --> " << to_alias << " : "
        << sanitizeMermaidTransitionLabel(buildTransitionLabel(tr)) << '\n';
  }

  // 根据配置高亮当前活跃叶子及非复合活跃状态
  if (options_.highlight_active) {
    const std::unordered_set<StateId> active_states =
        collectActiveStates(snapshot);
    std::vector<std::string> active_aliases;
    for (std::size_t i = 0; i < snapshot.states.size(); ++i) {
      const GraphStateInfo& info = snapshot.states[i];
      if (active_states.find(info.id) == active_states.end()) {
        continue;
      }
      // 当前节点是否存在子状态
      const bool has_children = children_map.find(info.id) != children_map.end();
      if (!info.is_composite && !has_children) {
        const std::unordered_map<StateId, std::string>::const_iterator it =
            alias_map.find(info.id);
        if (it != alias_map.end()) {
          active_aliases.push_back(it->second);
        }
      }
    }
    if (!active_aliases.empty()) {
      oss << "  classDef active_state fill:#d4edda,stroke:#28a745,stroke-width:2px\n";
      for (std::size_t i = 0; i < active_aliases.size(); ++i) {
        oss << "  class " << active_aliases[i] << " active_state\n";
      }
    }
  }

  return oss.str();
}

// 默认构造函数
DotExporter::DotExporter() : options_() {}

// 使用导出选项构造 DOT 导出器
DotExporter::DotExporter(DotOptions options) : options_(std::move(options)) {}

// 将状态机快照渲染为 Graphviz DOT 有向图文本
std::string DotExporter::exportGraph(const GraphSnapshot& snapshot) const {
  std::ostringstream oss;
  // 有向图显示名称
  const std::string graph_name =
      snapshot.machine_name.empty() ? std::string("easy_sm") : snapshot.machine_name;
  // 有向图布局方向
  const std::string rankdir =
      options_.rankdir.empty() ? std::string("TB") : options_.rankdir;

  oss << "digraph \"" << escapeLabel(graph_name) << "\" {\n";
  oss << "  rankdir=" << rankdir << ";\n";
  oss << "  compound=true;\n";

  // 生成唯一簇别名映射并汇总父子层级关系
  std::unordered_map<StateId, std::string> alias_map;
  std::unordered_set<std::string> used_aliases;
  used_aliases.insert("__start__");
  used_aliases.insert("__global__");
  std::unordered_set<StateId> registered_ids;
  for (std::size_t i = 0; i < snapshot.states.size(); ++i) {
    registered_ids.insert(snapshot.states[i].id);
  }
  for (std::size_t i = 0; i < snapshot.states.size(); ++i) {
    const StateId& state_id = snapshot.states[i].id;
    if (alias_map.find(state_id) != alias_map.end()) {
      continue;
    }
    // 清洗后的基础 DOT 别名
    const std::string base = sanitizeIdentifier(state_id);
    // 去重后的候选别名
    std::string candidate = base;
    // 别名冲突自增后缀
    std::size_t suffix = 1;
    while (used_aliases.find(candidate) != used_aliases.end()) {
      candidate = base + "_" + std::to_string(suffix++);
    }
    used_aliases.insert(candidate);
    alias_map[state_id] = candidate;
  }

  // 父节点到子节点列表的映射表
  std::unordered_map<StateId, std::vector<const GraphStateInfo*>> children_map;
  // 子状态到父状态的映射表，用于判断边是否跨越或落入同簇子树
  std::unordered_map<StateId, StateId> parent_map;
  // 顶层根节点列表
  std::vector<const GraphStateInfo*> root_nodes;
  for (std::size_t i = 0; i < snapshot.states.size(); ++i) {
    const GraphStateInfo& info = snapshot.states[i];
    if (info.parent.empty() || info.parent == builtin::kRootStateId ||
        registered_ids.find(info.parent) == registered_ids.end()) {
      root_nodes.push_back(&info);
    } else {
      children_map[info.parent].push_back(&info);
      if (parent_map.find(info.id) == parent_map.end()) {
        parent_map[info.id] = info.parent;
      }
    }
  }

  // 统计全部复合状态并为每个子图簇分配不冲突的隐形锚点与初始入口点名称
  std::unordered_set<StateId> composite_ids;
  for (std::size_t i = 0; i < snapshot.states.size(); ++i) {
    const GraphStateInfo& info = snapshot.states[i];
    // 子节点列表查找迭代器
    const std::unordered_map<StateId, std::vector<const GraphStateInfo*>>::
        const_iterator child_it = children_map.find(info.id);
    // 当前节点是否存在子状态标志
    const bool has_children =
        (child_it != children_map.end() && !child_it->second.empty());
    if (info.is_composite || has_children) {
      composite_ids.insert(info.id);
    }
  }

  // 已占用的 DOT 实体节点名称集合，防止隐形锚点与用户状态名冲突
  std::unordered_set<std::string> used_node_names;
  used_node_names.insert("__start__");
  used_node_names.insert("__global__");
  for (std::size_t i = 0; i < snapshot.states.size(); ++i) {
    used_node_names.insert(snapshot.states[i].id);
  }
  // 复合状态到簇内隐形锚点名称的映射表
  std::unordered_map<StateId, std::string> anchor_map;
  // 复合状态到簇内初始圆点名称的映射表
  std::unordered_map<StateId, std::string> start_node_map;
  for (std::size_t i = 0; i < snapshot.states.size(); ++i) {
    const StateId& state_id = snapshot.states[i].id;
    if (composite_ids.find(state_id) == composite_ids.end() ||
        anchor_map.find(state_id) != anchor_map.end()) {
      continue;
    }
    // 复合状态的合法别名引用
    const std::string& alias = alias_map[state_id];
    // 候选隐形锚点节点名称
    std::string anchor = "__anchor_" + alias;
    while (used_node_names.find(anchor) != used_node_names.end()) {
      anchor.push_back('_');
    }
    used_node_names.insert(anchor);
    anchor_map[state_id] = anchor;

    // 候选簇内初始圆点节点名称
    std::string start_node = "__start_" + alias;
    while (used_node_names.find(start_node) != used_node_names.end()) {
      start_node.push_back('_');
    }
    used_node_names.insert(start_node);
    start_node_map[state_id] = start_node;
  }

  // 输出顶层初始入口点（若初始状态为复合状态则附加 lhead 指向对应子图簇）
  if (!snapshot.initial_state.empty()) {
    // 顶层初始入口实际连接的 DOT 节点名称
    const std::string target_node = resolveDotEndpoint(
        snapshot.initial_state, composite_ids, anchor_map);
    oss << "  \"__start__\" [shape=point, width=0.2, label=\"\"];\n";
    oss << "  \"__start__\" -> \"" << escapeLabel(target_node) << "\"";
    if (composite_ids.find(snapshot.initial_state) != composite_ids.end()) {
      oss << " [lhead=\"cluster_" << alias_map[snapshot.initial_state] << "\"]";
    }
    oss << ";\n";
  }

  // 递归渲染状态节点与复合子图
  const std::unordered_set<StateId> active_states =
      collectActiveStates(snapshot);
  std::unordered_set<StateId> visited;
  for (std::size_t i = 0; i < root_nodes.size(); ++i) {
    renderDotNode(oss, "  ", *root_nodes[i], children_map, alias_map,
                  parent_map, composite_ids, anchor_map, start_node_map,
                  active_states, options_.highlight_active, visited);
  }

  // 若存在全局通配转移则声明全局菱形源节点
  bool has_global_rule = false;
  for (std::size_t i = 0; i < snapshot.transitions.size(); ++i) {
    if (snapshot.transitions[i].from == "*") {
      has_global_rule = true;
      break;
    }
  }
  if (has_global_rule) {
    oss << "  \"__global__\" [label=\"GLOBAL (*)\", shape=diamond];\n";
  }

  // 输出全部状态转移有向边
  for (std::size_t i = 0; i < snapshot.transitions.size(); ++i) {
    const GraphTransitionInfo& tr = snapshot.transitions[i];
    // 源端点是否为全局通配符标志
    const bool from_is_global = (tr.from == "*");
    // 规范化后的目标状态标识（内部转移与空目标回落至源状态）
    const StateId to_id =
        (tr.kind == TransitionKind::Internal || tr.to.empty()) ? tr.from : tr.to;
    // 目标端点是否为全局通配符标志
    const bool to_is_global = (to_id == "*");

    // 解析并转义后的 DOT 源节点名称
    const std::string from_name =
        from_is_global
            ? std::string("__global__")
            : escapeLabel(resolveDotEndpoint(tr.from, composite_ids, anchor_map));
    // 解析并转义后的 DOT 目标节点名称
    const std::string to_name =
        to_is_global
            ? std::string("__global__")
            : escapeLabel(resolveDotEndpoint(to_id, composite_ids, anchor_map));

    oss << "  \"" << from_name << "\" -> \"" << to_name << "\" [label=\""
        << escapeLabel(buildTransitionLabel(tr)) << "\"";
    if (tr.kind == TransitionKind::Internal || tr.kind == TransitionKind::Local) {
      oss << ", style=dashed";
    }
    if (!from_is_global &&
        composite_ids.find(tr.from) != composite_ids.end() &&
        (to_is_global || !isDotInSubtree(to_id, tr.from, parent_map))) {
      oss << ", ltail=\"cluster_" << alias_map[tr.from] << "\"";
    }
    if (!to_is_global &&
        composite_ids.find(to_id) != composite_ids.end() &&
        (from_is_global || !isDotInSubtree(tr.from, to_id, parent_map))) {
      oss << ", lhead=\"cluster_" << alias_map[to_id] << "\"";
    }
    oss << "];\n";
  }

  oss << "}\n";
  return oss.str();
}

}  // 结束 core 命名空间
}  // 结束 easy_sm 命名空间
