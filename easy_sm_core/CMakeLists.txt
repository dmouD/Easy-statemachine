cmake_minimum_required(VERSION 3.16)
project(easy_sm_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

find_package(Threads REQUIRED)

add_library(easy_sm_core
  src/clock.cpp
  src/logger.cpp
  src/cancel_token.cpp
  src/blackboard.cpp
  src/event.cpp
  src/state_context.cpp
  src/lambda_state.cpp
  src/task_registry.cpp
  src/visualizer.cpp
  src/state_machine.cpp
  src/builder.cpp
)
add_library(easy_sm_core::easy_sm_core ALIAS easy_sm_core)

set_target_properties(easy_sm_core PROPERTIES
  CXX_STANDARD 14
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
  POSITION_INDEPENDENT_CODE ON
  WINDOWS_EXPORT_ALL_SYMBOLS ON
)

target_compile_features(easy_sm_core PUBLIC cxx_std_14)

target_include_directories(easy_sm_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

target_link_libraries(easy_sm_core
  PUBLIC
    Threads::Threads
)

target_compile_options(easy_sm_core
  PUBLIC
    # 公开头文件含有中文诊断字符串，库和使用方都需按 UTF-8 解析
    $<$<COMPILE_LANG_AND_ID:CXX,MSVC>:/utf-8>
  PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
)

install(TARGETS easy_sm_core
  EXPORT easy_sm_coreTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(DIRECTORY include/
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

install(EXPORT easy_sm_coreTargets
  FILE easy_sm_coreTargets.cmake
  NAMESPACE easy_sm_core::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/easy_sm_core
)

configure_package_config_file(
  cmake/easy_sm_coreConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/easy_sm_coreConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/easy_sm_core
)

write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/easy_sm_coreConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)

install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/easy_sm_coreConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/easy_sm_coreConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/easy_sm_core
)

# 作为子目录接入时不启用本库测试，也不读写父项目的测试选项
if(NOT CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
  return()
endif()

# 允许独立构建后通过 easy_sm_core_DIR 直接引用构建目录
export(EXPORT easy_sm_coreTargets
  FILE "${CMAKE_CURRENT_BINARY_DIR}/easy_sm_coreTargets.cmake"
  NAMESPACE easy_sm_core::
)

# 未指定测试开关时，仅在本机已有 GTest 的情况下默认构建测试
if(NOT DEFINED BUILD_TESTING)
  find_package(GTest QUIET)
  option(BUILD_TESTING "构建核心库的单元测试" "${GTest_FOUND}")
endif()
include(CTest)

if(BUILD_TESTING)
  if(NOT TARGET GTest::gtest_main AND NOT TARGET GTest::Main)
    find_package(GTest REQUIRED)
  endif()
  # 兼容较早版本 FindGTest 模块提供的目标名称
  if(TARGET GTest::gtest_main)
    set(easy_sm_gtest_main GTest::gtest_main)
  else()
    set(easy_sm_gtest_main GTest::Main)
  endif()

  # 使用与核心库相同的语言标准注册测试程序
  function(easy_sm_core_add_gtest test_name source_file)
    set(target_name "test_${test_name}")
    add_executable(${target_name} ${source_file})
    set_target_properties(${target_name} PROPERTIES
      CXX_STANDARD 14
      CXX_STANDARD_REQUIRED ON
      CXX_EXTENSIONS OFF
    )
    target_link_libraries(${target_name}
      PRIVATE
        easy_sm_core::easy_sm_core
        ${easy_sm_gtest_main}
    )
    target_compile_options(${target_name}
      PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
    )
    add_test(
      NAME ${test_name}
      COMMAND ${target_name}
    )
    # 重入逻辑若发生死锁，让测试及时报告超时
    set_tests_properties(${test_name} PROPERTIES TIMEOUT 60)
  endfunction()

  easy_sm_core_add_gtest(easy_sm_core_m1_foundation test/test_m1_foundation.cpp)
  easy_sm_core_add_gtest(easy_sm_core_hsm_engine test/test_hsm_engine.cpp)
  easy_sm_core_add_gtest(easy_sm_core_preemption_queue test/test_preemption_queue.cpp)
  easy_sm_core_add_gtest(easy_sm_core_builder_export test/test_builder_export.cpp)
endif()
