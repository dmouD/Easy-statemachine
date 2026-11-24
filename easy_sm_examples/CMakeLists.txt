cmake_minimum_required(VERSION 3.16)
project(easy_sm_examples VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(easy_sm_core REQUIRED)
find_package(easy_sm_msgs REQUIRED)
find_package(easy_sm_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

add_library(easy_sm_examples SHARED
  src/patrol_machine.cpp
)
add_library(easy_sm_examples::easy_sm_examples ALIAS easy_sm_examples)

set_target_properties(easy_sm_examples PROPERTIES
  CXX_EXTENSIONS OFF
  POSITION_INDEPENDENT_CODE ON
)
target_compile_features(easy_sm_examples PUBLIC cxx_std_17)
target_include_directories(easy_sm_examples
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(easy_sm_examples
  PUBLIC
    builtin_interfaces::builtin_interfaces
    easy_sm_core::easy_sm_core
    easy_sm_msgs::easy_sm_msgs
    easy_sm_ros::easy_sm_ros
    geometry_msgs::geometry_msgs
    nav2_msgs::nav2_msgs
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
)
target_compile_options(easy_sm_examples
  PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
)

# 定义可执行文件构造辅助宏，统一开启严格告警与标准配置
function(easy_sm_examples_add_executable exe_name source_file)
  add_executable(${exe_name} ${source_file})
  set_target_properties(${exe_name} PROPERTIES
    CXX_EXTENSIONS OFF
  )
  target_compile_features(${exe_name} PRIVATE cxx_std_17)
  target_link_libraries(${exe_name}
    PRIVATE
      easy_sm_examples::easy_sm_examples
  )
  target_compile_options(${exe_name}
    PRIVATE
      $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
  )
endfunction()

easy_sm_examples_add_executable(patrol_self_check src/patrol_self_check_main.cpp)
easy_sm_examples_add_executable(patrol_demo_node src/patrol_demo_node.cpp)
easy_sm_examples_add_executable(nav2_stub_server_node src/nav2_stub_server_node.cpp)

install(TARGETS easy_sm_examples
  EXPORT easy_sm_examplesTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  patrol_self_check
  patrol_demo_node
  nav2_stub_server_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_export_targets(easy_sm_examplesTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(
  builtin_interfaces
  easy_sm_core
  easy_sm_msgs
  easy_sm_ros
  geometry_msgs
  nav2_msgs
  rclcpp
  rclcpp_action
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_patrol_example
    test/test_patrol_example.cpp
    TIMEOUT 30
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  )
  if(TARGET test_patrol_example)
    set_target_properties(test_patrol_example PROPERTIES
      CXX_EXTENSIONS OFF
    )
    target_compile_features(test_patrol_example PRIVATE cxx_std_17)
    # 注意：ament_add_gtest 内部使用无关键字签名，此处不可加 PRIVATE 或 PUBLIC
    target_link_libraries(test_patrol_example
      easy_sm_examples
    )
    target_compile_options(test_patrol_example
      PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
    )
  endif()
endif()

ament_package()
