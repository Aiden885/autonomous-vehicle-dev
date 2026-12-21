cmake_minimum_required(VERSION 3.16)
project(bug8_repro LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(bug8_repro_mbd STATIC
  ScaleValue/src/mbd/ScaleValue.cpp
  DirectBranchAssign/src/mbd/DirectBranchAssign.cpp
)
target_include_directories(bug8_repro_mbd PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/common/include
  ${CMAKE_CURRENT_SOURCE_DIR}/ScaleValue/include/mbd
  ${CMAKE_CURRENT_SOURCE_DIR}/DirectBranchAssign/include/mbd
)
target_compile_options(bug8_repro_mbd PRIVATE -Wall -Wextra)

add_executable(bug8_repro_orig_test tests/orig_test.cpp)
target_link_libraries(bug8_repro_orig_test PRIVATE bug8_repro_mbd)
target_compile_options(bug8_repro_orig_test PRIVATE -Wall -Wextra)
