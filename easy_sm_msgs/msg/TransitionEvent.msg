# 状态转移实时审计事件消息
builtin_interfaces/Time stamp  # 转移或拒绝事件发生的时间戳
string from_state              # 源叶子状态标识
string to_state                # 目标叶子状态标识
string event_id                # 触发本次转移的事件标识
string reason                  # 状态转移说明或被拒绝原因
bool accepted                  # 本次状态转移是否被接受执行
