cmake_minimum_required(VERSION 3.20)
project(CheckControlReplayAndClock VERSION 2.0.0 LANGUAGES C CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
if(NOT TARGET apa::ControlSupport)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib/src/control"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/apa_control_support")
endif()

add_library(CheckControlReplayAndClock SHARED src/mbd/CheckControlReplayAndClock.cpp)
add_library(apa::CheckControlReplayAndClock ALIAS CheckControlReplayAndClock)
target_link_libraries(CheckControlReplayAndClock PUBLIC apa::FuncModule PRIVATE apa::ControlSupport)
target_compile_features(CheckControlReplayAndClock PUBLIC cxx_std_20)
target_include_directories(CheckControlReplayAndClock PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(CheckControlReplayAndClock PRIVATE -Wall -Wextra -Wpedantic)
endif()
