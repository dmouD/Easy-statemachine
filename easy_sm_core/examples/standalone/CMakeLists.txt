cmake_minimum_required(VERSION 3.16)
project(easy_sm_demo LANGUAGES CXX)

# 默认从仓库源码构建，也可切换到外部提供的 CMake 包
option(EASY_SM_USE_PACKAGE "通过 find_package 查找核心库" OFF)
if(EASY_SM_USE_PACKAGE)
  find_package(easy_sm_core CONFIG REQUIRED)
else()
  add_subdirectory(../.. easy_sm_core EXCLUDE_FROM_ALL)
endif()

add_executable(easy_sm_demo main.cpp)
target_link_libraries(easy_sm_demo PRIVATE easy_sm_core::easy_sm_core)

# 应用可以独立启用自己的测试，无需构建核心库的 GTest 套件
include(CTest)
if(BUILD_TESTING)
  add_test(NAME standalone_transition COMMAND easy_sm_demo)
endif()

# Windows 下让示例直接加载与链接时匹配的动态库
if(WIN32)
  get_target_property(core_type easy_sm_core::easy_sm_core TYPE)
  if(core_type STREQUAL "SHARED_LIBRARY")
    add_custom_command(TARGET easy_sm_demo POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E copy_if_different
              "$<TARGET_FILE:easy_sm_core::easy_sm_core>"
              "$<TARGET_FILE_DIR:easy_sm_demo>"
      VERBATIM
    )
  endif()
endif()
