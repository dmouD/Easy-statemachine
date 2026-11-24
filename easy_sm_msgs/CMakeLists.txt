cmake_minimum_required(VERSION 3.16)
project(easy_sm_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/KeyValue.msg"
  "msg/StateInfo.msg"
  "msg/TransitionEvent.msg"
  "msg/StateMachineStatus.msg"
  "srv/PostEvent.srv"
  "srv/SwitchTask.srv"
  "srv/GetStatus.srv"
  "srv/ListStates.srv"
  "action/ExecuteTask.action"
  DEPENDENCIES
    builtin_interfaces
    action_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
