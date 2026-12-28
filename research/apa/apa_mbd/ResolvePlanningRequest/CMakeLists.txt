cmake_minimum_required(VERSION 3.20)
project(ResolvePlanningRequest VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
if(NOT TARGET apa::ValidateSlotGeometry)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ValidateSlotGeometry" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ValidateSlotGeometry")
endif()
if(NOT TARGET apa::NormalizePlanningFrame)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../NormalizePlanningFrame" "${CMAKE_CURRENT_BINARY_DIR}/_deps/NormalizePlanningFrame")
endif()
if(NOT TARGET apa::BuildTargetConstraints)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../BuildTargetConstraints" "${CMAKE_CURRENT_BINARY_DIR}/_deps/BuildTargetConstraints")
endif()
if(NOT TARGET apa::SelectRequestError)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../SelectRequestError" "${CMAKE_CURRENT_BINARY_DIR}/_deps/SelectRequestError")
endif()

add_library(ResolvePlanningRequest SHARED src/mbd/ResolvePlanningRequest.cpp)
add_library(apa::ResolvePlanningRequest ALIAS ResolvePlanningRequest)
target_link_libraries(ResolvePlanningRequest PUBLIC
  apa::FuncModule
  apa::ValidateSlotGeometry
  apa::NormalizePlanningFrame
  apa::BuildTargetConstraints
  apa::SelectRequestError)
target_compile_features(ResolvePlanningRequest PUBLIC cxx_std_20)
target_include_directories(ResolvePlanningRequest PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ResolvePlanningRequest PRIVATE -Wall -Wextra -Wpedantic)
endif()
