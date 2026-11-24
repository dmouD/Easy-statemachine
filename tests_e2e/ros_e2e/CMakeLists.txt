cmake_minimum_required(VERSION 3.16)
project(easy_sm_ros_e2e LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(easy_sm_core REQUIRED)
find_package(easy_sm_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(GTest REQUIRED)

find_package(easy_sm_ros QUIET)
find_package(easy_sm_examples QUIET)

# 始终构建 F11 纯 IDL C++17 消费者测试
add_executable(ros_e2e_f11_tests
  cpp/src/test_f11_idl_cpp.cpp
)
ament_target_dependencies(ros_e2e_f11_tests
  rclcpp
  easy_sm_msgs
)
target_link_libraries(ros_e2e_f11_tests
  GTest::gtest_main
)
target_compile_options(ros_e2e_f11_tests PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra>
)

if(easy_sm_ros_FOUND)
  message(STATUS "easy_sm_ros found: building full C++17 ROS 2 E2E harness")
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/ros_e2e_status.txt" "EASY_SM_ROS_AVAILABLE=1\n")

  add_executable(ros_e2e_tests
    cpp/src/test_tier1_ros_adapters.cpp
    cpp/src/test_tier2_ros_edges.cpp
    cpp/src/test_tier3_ros_pairwise.cpp
    cpp/src/test_tier4_ros_scenarios.cpp
  )
  target_include_directories(ros_e2e_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/cpp/include
  )
  ament_target_dependencies(ros_e2e_tests
    rclcpp
    rclcpp_action
    rclcpp_lifecycle
    easy_sm_core
    easy_sm_msgs
    easy_sm_ros
    rosgraph_msgs
    std_srvs
    example_interfaces
    lifecycle_msgs
    nav2_msgs
  )
  target_link_libraries(ros_e2e_tests
    GTest::gtest_main
  )
  target_compile_options(ros_e2e_tests PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra>
  )

  add_executable(ros_e2e_bridge_host
    cpp/src/bridge_host_node.cpp
  )
  ament_target_dependencies(ros_e2e_bridge_host
    rclcpp
    rclcpp_lifecycle
    easy_sm_core
    easy_sm_msgs
    easy_sm_ros
  )
  target_compile_options(ros_e2e_bridge_host PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra>
  )
else()
  message(STATUS "easy_sm_ros not found yet: skipping M4/M5 C++17 E2E targets (core-idl mode)")
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/ros_e2e_status.txt" "EASY_SM_ROS_AVAILABLE=0\n")
endif()
