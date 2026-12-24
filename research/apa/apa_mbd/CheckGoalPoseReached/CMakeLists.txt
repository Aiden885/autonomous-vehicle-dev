cmake_minimum_required(VERSION 3.20)
project(CheckGoalPoseReached VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

add_library(CheckGoalPoseReached SHARED src/mbd/CheckGoalPoseReached.cpp)
add_library(apa::CheckGoalPoseReached ALIAS CheckGoalPoseReached)
target_link_libraries(CheckGoalPoseReached PUBLIC apa::FuncModule)
target_compile_features(CheckGoalPoseReached PUBLIC cxx_std_20)
target_include_directories(CheckGoalPoseReached PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(CheckGoalPoseReached PRIVATE -Wall -Wextra -Wpedantic)
endif()
