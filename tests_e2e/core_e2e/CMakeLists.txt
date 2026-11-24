cmake_minimum_required(VERSION 3.16)
project(easy_sm_core_e2e LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(easy_sm_core REQUIRED)
find_package(GTest REQUIRED)
find_package(Threads REQUIRED)

add_executable(core_e2e_tests
  src/test_tier1_foundation.cpp
  src/test_tier1_engine.cpp
  src/test_tier2_foundation.cpp
  src/test_tier2_engine.cpp
  src/test_tier3_core_pairwise.cpp
  src/test_tier4_core_scenarios.cpp
)

set_target_properties(core_e2e_tests PROPERTIES
  CXX_STANDARD 14
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
)

target_include_directories(core_e2e_tests PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(core_e2e_tests PRIVATE
  easy_sm_core::easy_sm_core
  GTest::gtest_main
  Threads::Threads
)

target_compile_options(core_e2e_tests PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
)
