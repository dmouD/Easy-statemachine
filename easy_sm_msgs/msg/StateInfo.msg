# 当前活跃层次化状态栈快照消息
string leaf_state          # 当前所处的叶子状态标识
string[] active_path       # 从根到当前叶子的活跃状态路径列表
float64 time_in_state_sec  # 在当前状态中的累计驻留时间（秒）
bool is_preempting         # 是否正处于异步抢占清理阶段
