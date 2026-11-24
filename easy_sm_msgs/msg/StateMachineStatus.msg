# 状态机整体观测状态消息
string name                 # 状态机实例名称
bool running                # 状态机当前是否处于运行状态
StateInfo state             # 当前活跃状态详细信息快照
string[] available_events   # 当前活跃状态链及全局规则可响应的事件列表
