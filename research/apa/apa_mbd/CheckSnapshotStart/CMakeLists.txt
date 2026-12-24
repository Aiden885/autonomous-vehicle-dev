cmake_minimum_required(VERSION 3.20)
project(CheckSnapshotStart VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

add_library(CheckSnapshotStart SHARED src/mbd/CheckSnapshotStart.cpp)
add_library(apa::CheckSnapshotStart ALIAS CheckSnapshotStart)
target_link_libraries(CheckSnapshotStart PUBLIC apa::FuncModule)
target_compile_features(CheckSnapshotStart PUBLIC cxx_std_20)
target_include_directories(CheckSnapshotStart PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(CheckSnapshotStart PRIVATE -Wall -Wextra -Wpedantic)
endif()
