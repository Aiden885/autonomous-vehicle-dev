cmake_minimum_required(VERSION 3.20)
project(ArbitrateControlOutput VERSION 2.0.0 LANGUAGES C CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

add_library(ArbitrateControlOutput SHARED src/mbd/ArbitrateControlOutput.cpp)
add_library(apa::ArbitrateControlOutput ALIAS ArbitrateControlOutput)
target_link_libraries(ArbitrateControlOutput PUBLIC apa::FuncModule)
target_compile_features(ArbitrateControlOutput PUBLIC cxx_std_20)
target_include_directories(ArbitrateControlOutput PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ArbitrateControlOutput PRIVATE -Wall -Wextra -Wpedantic)
endif()
