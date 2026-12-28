cmake_minimum_required(VERSION 3.20)
project(CheckDecisionReplayAndClock VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
foreach(child IN ITEMS
    DetectDecisionReplay
    UpdateDecisionClockBaseline)
  if(NOT TARGET apa::${child})
    add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../${child}"
                     "${CMAKE_CURRENT_BINARY_DIR}/_deps/${child}")
  endif()
endforeach()

add_library(CheckDecisionReplayAndClock SHARED src/mbd/CheckDecisionReplayAndClock.cpp)
add_library(apa::CheckDecisionReplayAndClock ALIAS CheckDecisionReplayAndClock)
target_link_libraries(CheckDecisionReplayAndClock PUBLIC
  apa::FuncModule
  apa::DetectDecisionReplay
  apa::UpdateDecisionClockBaseline)
target_compile_features(CheckDecisionReplayAndClock PUBLIC cxx_std_20)
target_include_directories(CheckDecisionReplayAndClock PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(CheckDecisionReplayAndClock PRIVATE -Wall -Wextra -Wpedantic)
endif()
