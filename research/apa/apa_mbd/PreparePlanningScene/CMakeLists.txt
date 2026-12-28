cmake_minimum_required(VERSION 3.20)
project(PreparePlanningScene VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
if(NOT TARGET apa::InitializeScene)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../InitializeScene" "${CMAKE_CURRENT_BINARY_DIR}/_deps/InitializeScene")
endif()
if(NOT TARGET apa::CheckSnapshotStart)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../CheckSnapshotStart" "${CMAKE_CURRENT_BINARY_DIR}/_deps/CheckSnapshotStart")
endif()
if(NOT TARGET apa::SelectSceneError)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../SelectSceneError" "${CMAKE_CURRENT_BINARY_DIR}/_deps/SelectSceneError")
endif()

add_library(PreparePlanningScene SHARED src/mbd/PreparePlanningScene.cpp)
add_library(apa::PreparePlanningScene ALIAS PreparePlanningScene)
target_link_libraries(PreparePlanningScene PUBLIC
  apa::FuncModule
  apa::InitializeScene
  apa::CheckSnapshotStart
  apa::SelectSceneError)
target_compile_features(PreparePlanningScene PUBLIC cxx_std_20)
target_include_directories(PreparePlanningScene PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(PreparePlanningScene PRIVATE -Wall -Wextra -Wpedantic)
endif()
