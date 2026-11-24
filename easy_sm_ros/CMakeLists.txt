cmake_minimum_required(VERSION 3.16)
project(easy_sm_ros VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(easy_sm_core REQUIRED)
find_package(easy_sm_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(easy_sm_ros
  src/ros_clock.cpp
  src/ros_logger.cpp
  src/ros_bridge.cpp
  src/sm_node.cpp
)
add_library(easy_sm_ros::easy_sm_ros ALIAS easy_sm_ros)

set_target_properties(easy_sm_ros PROPERTIES
  CXX_EXTENSIONS OFF
  POSITION_INDEPENDENT_CODE ON
)

target_include_directories(easy_sm_ros
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(easy_sm_ros
  PUBLIC
    ${builtin_interfaces_TARGETS}
    easy_sm_core::easy_sm_core
    easy_sm_msgs::easy_sm_msgs
    ${lifecycle_msgs_TARGETS}
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    rclcpp_lifecycle::rclcpp_lifecycle
)

target_compile_options(easy_sm_ros
  PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
)

add_executable(sm_node
  src/sm_node_main.cpp
)

set_target_properties(sm_node PROPERTIES
  CXX_EXTENSIONS OFF
)

target_link_libraries(sm_node
  PRIVATE
    easy_sm_ros::easy_sm_ros
)

target_compile_options(sm_node
  PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
)

install(TARGETS easy_sm_ros
  EXPORT easy_sm_rosTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS sm_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_targets(easy_sm_rosTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(
  builtin_interfaces
  easy_sm_core
  easy_sm_msgs
  lifecycle_msgs
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(example_interfaces REQUIRED)
  find_package(rosgraph_msgs REQUIRED)

  # 定义 easy_sm_ros 集成测试目标创建辅助函数
  function(easy_sm_ros_add_gtest target_name source_file)
    ament_add_gtest(${target_name}
      ${source_file}
      TIMEOUT 30
      ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    )
    if(TARGET ${target_name})
      set_target_properties(${target_name} PROPERTIES
        CXX_EXTENSIONS OFF
      )
      target_include_directories(${target_name}
        PRIVATE
          ${CMAKE_CURRENT_SOURCE_DIR}/test
      )
      # 注意：ament_add_gtest 内部使用无关键字签名，此处不可加 PRIVATE 或 PUBLIC
      target_link_libraries(${target_name}
        easy_sm_ros
        ${example_interfaces_TARGETS}
        ${rosgraph_msgs_TARGETS}
      )
      target_compile_options(${target_name}
        PRIVATE
          $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
      )
    endif()
  endfunction()

  easy_sm_ros_add_gtest(test_ros_adapters test/test_ros_adapters.cpp)
  easy_sm_ros_add_gtest(test_ros_action_service test/test_ros_action_service.cpp)
  easy_sm_ros_add_gtest(test_ros_bridge test/test_ros_bridge.cpp)
endif()

ament_package()
