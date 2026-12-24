cmake_minimum_required(VERSION 3.20)
project(BuildTargetConstraints VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

add_library(BuildTargetConstraints SHARED src/mbd/BuildTargetConstraints.cpp)
add_library(apa::BuildTargetConstraints ALIAS BuildTargetConstraints)
target_link_libraries(BuildTargetConstraints PUBLIC apa::FuncModule)
target_compile_features(BuildTargetConstraints PUBLIC cxx_std_20)
target_include_directories(BuildTargetConstraints PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(BuildTargetConstraints PRIVATE -Wall -Wextra -Wpedantic)
endif()
