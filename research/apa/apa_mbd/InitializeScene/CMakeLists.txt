cmake_minimum_required(VERSION 3.20)
project(InitializeScene VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

add_library(InitializeScene SHARED src/mbd/InitializeScene.cpp)
add_library(apa::InitializeScene ALIAS InitializeScene)
target_link_libraries(InitializeScene PUBLIC apa::FuncModule)
target_compile_features(InitializeScene PUBLIC cxx_std_20)
target_include_directories(InitializeScene PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(InitializeScene PRIVATE -Wall -Wextra -Wpedantic)
endif()
