cmake_minimum_required(VERSION 3.18)
project(easy_sm_python LANGUAGES CXX)

# 使用构建前端选定的 Python 解释器和对应版本的开发头文件
find_package(Python REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 CONFIG REQUIRED)

# 将核心静态链接进扩展，避免在 Python 包中安装核心的头文件和独立动态库
set(BUILD_SHARED_LIBS OFF)
add_subdirectory(../easy_sm_core easy_sm_core EXCLUDE_FROM_ALL)
pybind11_add_module(_native MODULE NO_EXTRAS bindings.cpp)
target_link_libraries(_native PRIVATE easy_sm_core::easy_sm_core)
install(TARGETS _native LIBRARY DESTINATION easy_sm RUNTIME DESTINATION easy_sm)
