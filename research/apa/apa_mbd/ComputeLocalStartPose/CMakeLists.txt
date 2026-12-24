cmake_minimum_required(VERSION 3.20)
project(ComputeLocalStartPose VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

add_library(ComputeLocalStartPose SHARED src/mbd/ComputeLocalStartPose.cpp)
add_library(apa::ComputeLocalStartPose ALIAS ComputeLocalStartPose)
target_link_libraries(ComputeLocalStartPose PUBLIC apa::FuncModule)
target_compile_features(ComputeLocalStartPose PUBLIC cxx_std_20)
target_include_directories(ComputeLocalStartPose PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ComputeLocalStartPose PRIVATE -Wall -Wextra -Wpedantic)
endif()
