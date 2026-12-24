cmake_minimum_required(VERSION 3.20)
project(ComputeRoadGravityProjection VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

add_library(ComputeRoadGravityProjection SHARED src/mbd/ComputeRoadGravityProjection.cpp)
add_library(apa::ComputeRoadGravityProjection ALIAS ComputeRoadGravityProjection)
target_link_libraries(ComputeRoadGravityProjection PUBLIC apa::FuncModule)
target_compile_features(ComputeRoadGravityProjection PUBLIC cxx_std_20)
target_include_directories(ComputeRoadGravityProjection PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ComputeRoadGravityProjection PRIVATE -Wall -Wextra -Wpedantic)
endif()
