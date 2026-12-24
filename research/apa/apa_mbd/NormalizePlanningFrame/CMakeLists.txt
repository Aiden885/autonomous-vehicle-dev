cmake_minimum_required(VERSION 3.20)
project(NormalizePlanningFrame VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
if(NOT TARGET apa::ComputeLocalStartPose)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ComputeLocalStartPose"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/ComputeLocalStartPose")
endif()
if(NOT TARGET apa::TransformSlotToLocalFrame)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../TransformSlotToLocalFrame"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/TransformSlotToLocalFrame")
endif()

add_library(NormalizePlanningFrame SHARED src/mbd/NormalizePlanningFrame.cpp)
add_library(apa::NormalizePlanningFrame ALIAS NormalizePlanningFrame)
target_link_libraries(NormalizePlanningFrame PUBLIC
  apa::FuncModule
  apa::ComputeLocalStartPose
  apa::TransformSlotToLocalFrame)
target_compile_features(NormalizePlanningFrame PUBLIC cxx_std_20)
target_include_directories(NormalizePlanningFrame PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(NormalizePlanningFrame PRIVATE -Wall -Wextra -Wpedantic)
endif()
