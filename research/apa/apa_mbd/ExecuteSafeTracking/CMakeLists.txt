cmake_minimum_required(VERSION 3.20)
project(ExecuteSafeTracking VERSION 2.0.0 LANGUAGES C CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
if(NOT TARGET apa::ControlSupport)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib/src/control"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/apa_control_support")
endif()
foreach(child IN ITEMS
    CheckControlReplayAndClock
    ComputeSegmentTrackingPose
    ProposeLongitudinalAndSteer
    CheckSafetyAndCommit)
  if(NOT TARGET apa::${child})
    add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../${child}"
                     "${CMAKE_CURRENT_BINARY_DIR}/_deps/${child}")
  endif()
endforeach()

add_library(ExecuteSafeTracking SHARED src/mbd/ExecuteSafeTracking.cpp)
add_library(apa::ExecuteSafeTracking ALIAS ExecuteSafeTracking)
target_link_libraries(ExecuteSafeTracking PUBLIC
  apa::FuncModule
  apa::ControlSupport
  apa::CheckControlReplayAndClock
  apa::ComputeSegmentTrackingPose
  apa::ProposeLongitudinalAndSteer
  apa::CheckSafetyAndCommit)
target_compile_features(ExecuteSafeTracking PUBLIC cxx_std_20)
target_include_directories(ExecuteSafeTracking PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ExecuteSafeTracking PRIVATE -Wall -Wextra -Wpedantic)
endif()
